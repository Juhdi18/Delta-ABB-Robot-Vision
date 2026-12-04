#!/usr/bin/env python3
"""
Pick & place robot delta berbasis vision 1-shot + gripper vakum (Gazebo).

Alur kerja:
1. Robot bergerak/menunggu di posisi rekam (`capture_offset`, default [0, 0, 0] = home).
2. Setelah gripper siap dan jeda `start_delay`, node memanggil service
   /getpos_vision/capture tepat 1 KALI (getpos_vision tidak memproses terus-menerus).
3. Hasil rekaman disimpan ke self.recorded_objects & self.scene['objects'],
   lalu masuk ke _plan() dan dieksekusi oleh Sequencer.
"""
import json
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory
from delta_kinematics import DeltaIRB390
from delta_gz_utils import CommandBuilder, load_controller_joints, load_joint_limits
from pick_place_logic import Sequencer, build_steps, load_scene, validate_steps


class DeltaVision(Node):
    def __init__(self):
        super().__init__('delta_vision')
        # Sinkronkan dengan /clock Gazebo agar kecepatan & timeout sesuai waktu simulasi
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter('loop', False)
        self.declare_parameter('auto_capture', True)
        self.declare_parameter('start_delay', 2.0)
        self.declare_parameter('capture_offset', [0.0, 0.0, 0.3])

        share = get_package_share_directory('delta_juhdi')
        self.scene = load_scene(os.path.join(share, 'config', 'pick_place.yaml'))
        self.kin = DeltaIRB390(os.path.join(share, 'config', 'manifest.json'))
        self.cb = CommandBuilder(
            self.kin,
            load_controller_joints(os.path.join(share, 'config', 'delta_controllers.yaml')),
            load_joint_limits(os.path.join(share, 'urdf', 'irb390.urdf')),
        )
        self.loop = bool(self.get_parameter('loop').value)
        self.auto_capture = bool(self.get_parameter('auto_capture').value)
        self.capture_offset = [float(v) for v in self.get_parameter('capture_offset').value]
        self.reverse = False

        # State: IDLE | WAIT_CAPTURE | CAPTURING | EXECUTING
        self.state = 'WAIT_CAPTURE' if self.auto_capture else 'IDLE'
        self.valid = False
        self.steps = []
        self.th = None
        self.seq = None
        self.recorded_objects = []

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub_t = self.create_publisher(Point, '/delta_target_offset', 10)
        self.pub_v = self.create_publisher(Bool, '/vacuum_gripper/enable', 10)
        self.create_subscription(Bool, '/vacuum_gripper/grasped', lambda m: setattr(self, 'grasped', m.data), latched)
        self.create_subscription(Bool, '/vacuum_gripper/ready', lambda m: setattr(self, 'gripper_ready', m.data), latched)

        self.cli_capture = self.create_client(Trigger, '/getpos_vision/capture')
        self.create_service(Trigger, '/delta_vision/record_and_plan', self._srv_record_and_plan)

        self.grasped, self.gripper_ready = False, False
        self.start_at, self.vac_sent, self.vac_t = None, None, 0.0
        self.create_timer(0.02, self.tick)
        self.get_logger().info(
            f'delta_vision siap | auto_capture={self.auto_capture} | capture_offset={self.capture_offset}'
        )

    def trigger_capture_and_plan(self):
        """Panggil service /getpos_vision/capture 1 kali (non-blocking) lalu masuk _plan()."""
        if self.state == 'CAPTURING':
            return False
        if not self.cli_capture.service_is_ready():
            self.get_logger().warn('Service /getpos_vision/capture belum tersedia, menunggu...')
            return False

        self.state = 'CAPTURING'
        future = self.cli_capture.call_async(Trigger.Request())
        future.add_done_callback(self._on_capture_done)
        self.get_logger().info('Meminta rekaman posisi 1x ke /getpos_vision/capture...')
        return True

    def _on_capture_done(self, future):
        try:
            res = future.result()
        except Exception as e:
            self.get_logger().error(f'Gagal memanggil /getpos_vision/capture: {e}')
            self.state = 'IDLE'
            return

        if not res.success:
            self.get_logger().warn(f'Rekam gagal: {res.message}')
            self.state = 'IDLE'
            return

        try:
            objects = json.loads(res.message)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Format respons vision tidak valid: {e}')
            self.state = 'IDLE'
            return

        if not objects:
            self.get_logger().warn('Tidak ada objek terdeteksi pada posisi rekam.')
            self.state = 'IDLE'
            return

        # 1. Simpan snapshot hasil rekaman 1x
        self.recorded_objects = [dict(obj) for obj in objects]

        # 2. Masukkan ke self.scene['objects'] dan buat place_slots per warna (3 kolom x N baris)
        #    Semua titik berada di X=[0.32..0.44] dan Y=[-0.24..+0.24] agar terjangkau IK (muat >= 9 kubus/warna)
        color_base_y = {'Merah': -0.24, 'Hijau': -0.055, 'Biru': 0.13}
        color_count = {}
        objects_list = []
        slots_list = []

        for obj in self.recorded_objects:
            color = obj.get('color', 'Merah')
            idx = color_count.get(color, 0)
            color_count[color] = idx + 1

            row, col = divmod(idx, 3)
            slot_x = 0.32 + row * 0.06
            slot_y = color_base_y.get(color, -0.055) + col * 0.055

            objects_list.append({
                'name': obj['label'],
                'size': [0.05, 0.05, 0.05],
                'xy': [float(obj['x']), float(obj['y'])],
            })
            slots_list.append([slot_x, slot_y])

        self.scene['objects'] = objects_list
        self.scene['place_slots'] = slots_list

        # 3. Masuk ke _plan()
        self.reverse = False
        self.valid = self._plan()
        if self.valid:
            self.start_at = self._now()
            self.state = 'EXECUTING'
            self.get_logger().info(
                f'Rekam 1x berhasil ({len(self.recorded_objects)} objek) -> '
                f'_plan() valid ({len(self.steps)} langkah). Mulai eksekusi.'
            )
        else:
            self.state = 'IDLE'

    def _srv_record_and_plan(self, request, response):
        ok = self.trigger_capture_and_plan()
        response.success = ok
        response.message = (
            'Permintaan rekam 1x dikirim ke /getpos_vision/capture.'
            if ok else 'Gagal memulai rekam (sedang merekam atau service vision belum siap).'
        )
        return response

    def _plan(self):
        self.steps, self.th = build_steps(self.scene, self.kin, reverse=self.reverse)
        bad = validate_steps(self.steps, self.th, self.th, self.cb)
        if bad:
            for b in bad:
                self.get_logger().error('lintasan tidak terjangkau: ' + b)
            self.get_logger().error('perbaiki posisi objek / pick_place.yaml -> robot TIDAK digerakkan')
            return False
        self.seq = Sequencer(self.steps, self.th, self.scene)
        return True

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        now = self._now()

        # Tahap 1: Bergerak ke posisi rekam & tunggu siap, lalu rekam 1x
        if self.state == 'WAIT_CAPTURE':
            if not self.gripper_ready:
                return
            self.pub_t.publish(Point(
                x=self.capture_offset[0],
                y=self.capture_offset[1],
                z=self.capture_offset[2],
            ))
            if self.start_at is None:
                delay = float(self.get_parameter('start_delay').value)
                self.start_at = now + delay
                self.get_logger().info(
                    f'Menuju posisi rekam {self.capture_offset}, mulai rekam dalam {delay:.1f} s'
                )
            if now >= self.start_at:
                self.trigger_capture_and_plan()
            return

        if self.state != 'EXECUTING' or not self.valid:
            return

        # Tahap 2: Eksekusi lintasan hasil _plan()
        n_log = len(self.seq.log)
        tip, vac, done = self.seq.update(now, self.grasped)
        for t, msg in self.seq.log[n_log:]:
            self.get_logger().info('[%6.1f s] %s' % (t - self.start_at, msg))
        off = tip - self.th
        self.pub_t.publish(Point(x=float(off[0]), y=float(off[1]), z=float(off[2])))
        if vac != self.vac_sent or now - self.vac_t > 1.0:
            self.pub_v.publish(Bool(data=bool(vac)))
            self.vac_sent, self.vac_t = vac, now
        if done:
            if self.seq.failed:
                self.get_logger().warn('selesai, objek gagal dihisap: %s' % self.seq.failed)
            if self.loop:
                self.reverse = not self.reverse
                self.get_logger().info('siklus selesai -> ulangi (reverse=%s)' % self.reverse)
                self.valid = self._plan()
                self.start_at = now + 1.0
            else:
                self.get_logger().info('SELESAI. Robot kembali ke home.')
                self.valid = False
                self.state = 'IDLE'


def main():
    rclpy.init()
    node = DeltaVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
