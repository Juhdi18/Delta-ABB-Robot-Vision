#!/usr/bin/env python3
"""
Demo pick & place robot delta + gripper vakum (Gazebo).

Urutan per objek:  di atas objek -> turun -> vakum ON (tunggu terhisap) -> naik -> di atas tujuan -> turun
                   -> vakum OFF -> naik.   Setelah semua objek: kembali ke home.
Gerak dikirim sbg offset-dari-home ke /delta_target_offset (dikerjakan delta_gz_commander.py mode:=topic);
vakum dikendalikan lewat /vacuum_gripper/enable (vacuum_gripper.py).

Parameter:  loop (bool, default false)  ulangi terus, arah bolak-balik (meja kiri <-> kanan)
            start_delay (s, default 2.0)
Semua koordinat/kecepatan ada di config/pick_place.yaml. Lintasan divalidasi IK dulu; bila ada titik di luar
workspace node berhenti dan mencetak titik yg bermasalah (robot tidak digerakkan).
"""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory
from delta_kinematics import DeltaIRB390
from delta_gz_utils import CommandBuilder, load_controller_joints, load_joint_limits
from pick_place_logic import Sequencer, build_steps, load_scene, validate_steps


class DeltaVision(Node):
    def __init__(self):
        super().__init__('delta_vision')
        self.declare_parameter('loop', False)
        self.declare_parameter('start_delay', 2.0)
        share = get_package_share_directory('delta_juhdi')
        self.scene = load_scene(os.path.join(share, 'config', 'pick_place.yaml'))
        self.kin = DeltaIRB390(os.path.join(share, 'config', 'manifest.json'))
        self.cb = CommandBuilder(self.kin, load_controller_joints(os.path.join(share, 'config', 'delta_controllers.yaml')),
                                 load_joint_limits(os.path.join(share, 'urdf', 'irb390.urdf')))
        self.loop = bool(self.get_parameter('loop').value)
        self.reverse = False
        self.valid = self._plan()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_t = self.create_publisher(Point, '/delta_target_offset', 10)
        self.pub_v = self.create_publisher(Bool, '/vacuum_gripper/enable', 10)
        self.create_subscription(Bool, '/vacuum_gripper/grasped', lambda m: setattr(self, 'grasped', m.data), latched)
        self.create_subscription(Bool, '/vacuum_gripper/ready', lambda m: setattr(self, 'gripper_ready', m.data), latched)
        self.grasped, self.gripper_ready = False, False
        self.start_at, self.vac_sent, self.vac_t = None, None, 0.0
        self.create_timer(0.02, self.tick)
        self.get_logger().info('delta_pick_place: %d langkah, menunggu vacuum_gripper siap...' % len(self.steps))

    def _plan(self):
        self.steps, self.th = build_steps(self.scene, self.kin, reverse=self.reverse)
        bad = validate_steps(self.steps, self.th, self.th, self.cb)
        if bad:
            for b in bad:
                self.get_logger().error('lintasan tidak terjangkau: ' + b)
            self.get_logger().error('perbaiki config/pick_place.yaml -> robot TIDAK digerakkan')
            return False
        self.seq = Sequencer(self.steps, self.th, self.scene)
        return True

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if not self.valid:
            return
        now = self._now()
        if self.start_at is None:
            if not self.gripper_ready:
                return
            self.start_at = now + float(self.get_parameter('start_delay').value)
            self.get_logger().info('mulai dalam %.1f s' % float(self.get_parameter('start_delay').value))
        if now < self.start_at:
            return
        n_log = len(self.seq.log)
        tip, vac, done = self.seq.update(now, self.grasped)
        for t, msg in self.seq.log[n_log:]:
            self.get_logger().info('[%6.1f s] %s' % (t - self.start_at, msg))
        off = tip - self.th
        self.pub_t.publish(Point(x=float(off[0]), y=float(off[1]), z=float(off[2])))
        if vac != self.vac_sent or now - self.vac_t > 1.0:       # kirim saat berubah + refresh 1 Hz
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


def main():
    rclpy.init()
    rclpy.spin(DeltaPickPlace())


if __name__ == '__main__':
    main()
