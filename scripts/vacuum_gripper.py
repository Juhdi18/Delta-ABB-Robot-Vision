#!/usr/bin/env python3
"""
Gripper vakum (simulasi) untuk Gazebo.

Cara kerja
  * Di URDF Gazebo ada satu plugin DetachableJoint per objek (parent_link = tool_flange). Plugin membuat/melepas
    joint 'fixed' antara tool_flange dan objek lewat topik  /vacuum/<objek>/attach|detach  (std_msgs/Empty).
  * Node ini adalah "pompa vakum": saat /vacuum_gripper/enable = true ia memantau ujung cup (TF 'vacuum_cup_tip')
    dan pose objek (/world/<world>/pose/info). Begitu sisi atas sebuah objek masuk jangkauan cup
    (attach_max_xy / attach_max_z di config/pick_place.yaml) -> kirim 'attach'. enable = false -> 'detach'.

Topik
  sub  /vacuum_gripper/enable    std_msgs/Bool      true = vakum ON
  pub  /vacuum_gripper/grasped   std_msgs/Bool      true = ada objek terhisap   (latched)
  pub  /vacuum_gripper/holding   std_msgs/String    nama objek terhisap / ''    (latched)
  pub  /vacuum_gripper/ready     std_msgs/Bool      true = inisialisasi selesai (latched)

Catatan: plugin DetachableJoint (Gazebo <= Harmonic) langsung 'attach' saat start; maka di awal node ini
mengirim 'detach' berulang ke semua objek sampai siap.

Manual:  ros2 topic pub --once /vacuum_gripper/enable std_msgs/msg/Bool "{data: true}"
"""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory
from pick_place_logic import load_scene, object_rest_xyz, pick_candidate


class VacuumGripper(Node):
    def __init__(self):
        super().__init__('vacuum_gripper')
        share = get_package_share_directory('delta_juhdi')
        self.scene = load_scene(os.path.join(share, 'config', 'pick_place.yaml'))
        self.declare_parameter('init_time', 3.0)          # detik (waktu sim) mengirim detach awal
        self.declare_parameter('confirm_timeout', 1.5)    # tunggu state 'attached' dari Gazebo
        self.declare_parameter('tip_frame', 'vacuum_cup_tip')
        self.declare_parameter('world_frame', 'world')
        self.names = [o['name'] for o in self.scene['objects']]
        self.nominal = {o['name']: tuple(object_rest_xyz(self.scene, o)) for o in self.scene['objects']}
        self.poses, self.state = {}, {}
        self.enable, self.holding, self.pending = False, None, None
        self.ready, self.t0, self.last_detach, self.last_warn, self.warned = False, None, -1e9, -1e9, set()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_grasped = self.create_publisher(Bool, '/vacuum_gripper/grasped', latched)
        self.pub_holding = self.create_publisher(String, '/vacuum_gripper/holding', latched)
        self.pub_ready = self.create_publisher(Bool, '/vacuum_gripper/ready', latched)
        self.attach = {n: self.create_publisher(Empty, '/vacuum/%s/attach' % n, 10) for n in self.names}
        self.detach = {n: self.create_publisher(Empty, '/vacuum/%s/detach' % n, 10) for n in self.names}
        for n in self.names:
            self.create_subscription(String, '/vacuum/%s/state' % n, lambda m, n=n: self.state.__setitem__(n, m.data), 10)
        self.create_subscription(Bool, '/vacuum_gripper/enable', self.on_enable, 10)
        self.create_subscription(TFMessage, '/world/%s/pose/info' % self.scene['world_name'], self.on_poses, qos_profile_sensor_data)

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self._publish(False, '')
        self.pub_ready.publish(Bool(data=False))
        self.create_timer(0.05, self.tick)
        self.get_logger().info('vacuum_gripper: %d objek %s, menunggu inisialisasi...' % (len(self.names), self.names))

    # ------------------------------------------------------------------ util
    def _t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, grasped, holding):
        self.pub_grasped.publish(Bool(data=grasped))
        self.pub_holding.publish(String(data=holding))

    def _tip(self):
        try:
            tr = self.tf_buf.lookup_transform(self.get_parameter('world_frame').value,
                                              self.get_parameter('tip_frame').value, rclpy.time.Time()).transform.translation
            return (tr.x, tr.y, tr.z)
        except Exception:
            return None

    def _poses(self):
        out = dict(self.nominal)          # cadangan: posisi awal di atas meja
        missing = [n for n in self.names if n not in self.poses]
        if missing and 'pose' not in self.warned:
            self.warned.add('pose')
            self.get_logger().warn('pose %s belum diterima dari Gazebo -> pakai posisi nominal (cek bridge /world/%s/pose/info)'
                                   % (missing, self.scene['world_name']))
        out.update(self.poses)
        return out

    # ------------------------------------------------------------------ callback
    def on_enable(self, m):
        if m.data == self.enable:
            return
        self.enable = m.data
        self.get_logger().info('vakum %s' % ('ON' if self.enable else 'OFF'))
        if not self.enable:
            target = self.holding or (self.pending[0] if self.pending else None)
            if target:
                self.detach[target].publish(Empty())
                self.get_logger().info('lepas objek: %s' % target)
            self.holding, self.pending = None, None
            self._publish(False, '')

    def on_poses(self, msg):
        for tf in msg.transforms:
            n = tf.child_frame_id.split('/')[-1].split('::')[-1]
            if n in self.nominal:
                p = tf.transform.translation
                self.poses[n] = (p.x, p.y, p.z)

    # ------------------------------------------------------------------ loop
    def tick(self):
        t = self._t()
        if self.t0 is None:
            self.t0 = t
        if not self.ready:
            el = t - self.t0
            if t - self.last_detach >= 0.5:            # lepas objek yg mungkin ter-attach otomatis saat start
                self.last_detach = t
                for n in self.names:
                    self.detach[n].publish(Empty())
            still = [n for n in self.names if self.state.get(n) == 'attached']
            if el >= self.get_parameter('init_time').value and (not still or el > self.get_parameter('init_time').value + 5.0):
                if still:
                    self.get_logger().warn('masih attached setelah init: %s' % still)
                self.ready = True
                self.pub_ready.publish(Bool(data=True))
                self.get_logger().info('vacuum_gripper SIAP')
            return

        if self.pending:                               # menunggu konfirmasi dari plugin
            name, ts = self.pending
            if self.state.get(name) == 'attached' or t - ts > self.get_parameter('confirm_timeout').value:
                if self.state.get(name) != 'attached':
                    self.get_logger().warn('tidak ada konfirmasi state dari Gazebo utk %s, dianggap terhisap' % name)
                self.holding, self.pending = name, None
                self._publish(True, name)
                self.get_logger().info('TERHISAP: %s' % name)
            return

        if self.enable and self.holding is None:
            tip = self._tip()
            if tip is None:
                if t - self.last_warn >= 1.0:
                    self.last_warn = t
                    self.get_logger().warn('TF vacuum_cup_tip belum tersedia!')
                return
            poses = self._poses()
            cand = pick_candidate(tip, poses, self.scene)
            if cand:
                self.state[cand] = None
                self.attach[cand].publish(Empty())
                self.pending = (cand, t)
            elif t - self.last_warn >= 1.0:
                self.last_warn = t
                # Log objek terdekat agar mudah mendiagnosis selisih XY / Z
                best_n, best_dxy, best_dz = None, 1e9, 0.0
                for o in self.scene['objects']:
                    p = poses.get(o['name'])
                    if p is None:
                        continue
                    top = p[2] + o['size'][2] / 2.0
                    dxy = ((tip[0] - p[0]) ** 2 + (tip[1] - p[1]) ** 2) ** 0.5
                    if dxy < best_dxy:
                        best_n, best_dxy, best_dz = o['name'], dxy, tip[2] - top
                self.get_logger().warn(
                    f'Gagal hisap: tip=({tip[0]:.3f}, {tip[1]:.3f}, {tip[2]:.3f}) | '
                    f'terdekat={best_n} dxy={best_dxy:.3f}m dz={best_dz:.3f}m'
                )


def main():
    rclpy.init()
    rclpy.spin(VacuumGripper())


if __name__ == '__main__':
    main()
