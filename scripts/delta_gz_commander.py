#!/usr/bin/env python3
"""
Commander Gazebo utk IRB 390 (kinematic-replay).

Hitung IK (DeltaIRB390) lalu kirim posisi SEMUA 25 joint (aktif + pasif + virtual) ke
forward_command_controller `delta_position_controller` (topic /delta_position_controller/commands).
Pengganti delta_demo.py / delta_slider.py yg publish /joint_states (di Gazebo, /joint_states
dipublish oleh joint_state_broadcaster -- jangan publish ke topic itu lagi).

Mode (param `mode`):
  circle : lingkaran (sama seperti delta_demo.py), amplitudo di-ramp 0->penuh selama `ramp` detik
  topic  : ikut offset dari home di topic /delta_target_offset (geometry_msgs/Point, meter),
           digerakkan dgn batas kecepatan `max_speed` (m/s) agar tidak "melompat"
"""
import os
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray
from ament_index_python.packages import get_package_share_directory
from delta_kinematics import DeltaIRB390
from delta_gz_utils import CommandBuilder, load_controller_joints, load_joint_limits


class DeltaGzCommander(Node):
    def __init__(self):
        super().__init__('delta_gz_commander')
        self.declare_parameter('mode', 'circle')
        self.declare_parameter('radius', 0.2)
        self.declare_parameter('z_amp', 0.05)
        self.declare_parameter('ramp', 2.0)
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('tool_rate', 1.0)
        self.mode = self.get_parameter('mode').value

        share = get_package_share_directory('delta_juhdi')
        joints = load_controller_joints(os.path.join(share, 'config', 'delta_controllers.yaml'))
        limits = load_joint_limits(os.path.join(share, 'urdf', 'irb390.urdf'))
        kin = DeltaIRB390(os.path.join(share, 'config', 'manifest.json'))
        self.cb = CommandBuilder(kin, joints, limits)

        self.pub = self.create_publisher(Float64MultiArray, '/delta_position_controller/commands', 10)
        self.target = np.zeros(3)      # offset dari home (mode topic)
        self.cur = np.zeros(3)         # offset terkini setelah rate-limit
        self.last_ok = self.cb.home_command()
        self.t0 = None
        self.sub = self.create_subscription(Point, '/delta_target_offset', self.on_target, 10)
        self.dt = 1.0 / float(self.get_parameter('rate').value)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info('mode=%s, %d joint -> /delta_position_controller/commands' % (self.mode, len(joints)))

    def on_target(self, m):
        self.target = np.array([m.x, m.y, m.z])

    def tick(self):
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9
        if self.mode == 'circle':
            k = min(1.0, t / max(1e-6, self.get_parameter('ramp').value))
            r, za = self.get_parameter('radius').value, self.get_parameter('z_amp').value
            # k (ramp 0->1) membuat offset awal = 0 (= home), jadi tidak ada lompatan saat start
            self.cur = k * np.array([r * np.cos(t), r * np.sin(t), za * np.sin(2 * t)])
        else:
            step = self.get_parameter('max_speed').value * self.dt
            d = self.target - self.cur
            n = np.linalg.norm(d)
            self.cur = self.target.copy() if n <= step else self.cur + d / n * step
        # JANGAN di-wrap: axis4_tool kontinu; wrap 2*pi = lompatan error -> spin balik cepat
        tool = self.get_parameter('tool_rate').value * t
        cmd, clamped = self.cb.build(self.cur, tool)
        if cmd is None:
            self.get_logger().warn('target di luar workspace -> tahan pose terakhir', throttle_duration_sec=2.0)
            cmd = self.last_ok
        else:
            self.last_ok = cmd
            if clamped:
                self.get_logger().warn('diklem ke batas URDF: %s' % clamped, throttle_duration_sec=2.0)
        self.pub.publish(Float64MultiArray(data=cmd))


def main():
    rclpy.init()
    rclpy.spin(DeltaGzCommander())


if __name__ == '__main__':
    main()
