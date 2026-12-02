#!/usr/bin/env python3
"""Demo: platform menggambar lingkaran + tool berputar. Publish SEMUA joint ke /joint_states."""
import os, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from delta_kinematics import DeltaIRB390


class DeltaDemo(Node):
    def __init__(self):
        super().__init__('delta_demo')
        man = os.path.join(get_package_share_directory('delta_juhdi'), 'config', 'manifest.json')
        self.k = DeltaIRB390(man)
        self.home = self.k.home
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.t0 = self.get_clock().now()
        self.create_timer(0.02, self.tick)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        target = self.home + np.array([0.2 * np.cos(t), 0.2 * np.sin(t), 0.05 * np.sin(2 * t)])
        q = self.k.ik(target, tool_angle=t)
        if q is None:
            self.get_logger().warn('target di luar workspace', throttle_duration_sec=2.0)
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(q.keys())
        msg.position = [float(v) for v in q.values()]
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(DeltaDemo())


if __name__ == '__main__':
    main()
