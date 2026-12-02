#!/usr/bin/env python3
"""Demo: kontrol posisi X, Y, Z robot Delta menggunakan slider Tkinter."""
import os
import threading
import tkinter as tk
from ament_index_python.packages import get_package_share_directory
from delta_kinematics import DeltaIRB390
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

x = 0.0
y = 0.0
z = 0.0


class DeltaDemo(Node):

  def __init__(self):
    super().__init__('delta_demo')
    man = os.path.join(
        get_package_share_directory('delta_juhdi'), 'config', 'manifest.json'
    )
    self.k = DeltaIRB390(man)
    self.home = self.k.home
    self.pub = self.create_publisher(JointState, 'joint_states', 10)
    self.t0 = self.get_clock().now()
    self.create_timer(0.02, self.tick)

  def tick(self):
    global x, y, z
    t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    # Target posisi diambil dari nilai slider (x, y, z) ditambah posisi home
    target = self.home + np.array([x, y, z])

    q = self.k.ik(target, tool_angle=t)
    if q is None:
      self.get_logger().warn(
          'target di luar workspace', throttle_duration_sec=2.0
      )
      return

    msg = JointState()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.name = list(q.keys())
    msg.position = [float(v) for v in q.values()]
    self.pub.publish(msg)


# Fungsi untuk menjalankan ROS 2 di thread terpisah
def ros_spin_thread(node):
  rclpy.spin(node)


def buat_gui():
  root = tk.Tk()
  root.title('Kontrol Posisi Robot Delta')
  root.geometry('400x260')

  def update_x(val):
    global x
    x = float(val)

  def update_y(val):
    global y
    y = float(val)

  def update_z(val):
    global z
    z = float(val)

  # Fungsi bantu agar tidak menulis ulang kode slider 3 kali
  def tambah_slider(label_teks, fungsi_callback):
    frame = tk.Frame(root)
    frame.pack(pady=8)
    tk.Label(frame, text=label_teks, width=10, font=('Arial', 11)).pack(
        side=tk.LEFT
    )
    slider = tk.Scale(
        frame,
        from_=-0.3,  # Batas minimum (meter) - sesuaikan dengan workspace robot
        to=0.3,  # Batas maksimum (meter)
        resolution=0.01,  # Ketelitian geser 1 cm (0.01 m)
        orient=tk.HORIZONTAL,
        length=250,
        command=fungsi_callback,
    )
    slider.set(0.0)
    slider.pack(side=tk.LEFT)

  tambah_slider('Offset X (m):', update_x)
  tambah_slider('Offset Y (m):', update_y)
  tambah_slider('Offset Z (m):', update_z)

  root.mainloop()


def main():
  rclpy.init()
  node = DeltaDemo()

  # Jalankan ROS 2 di background thread
  thread_ros = threading.Thread(
      target=ros_spin_thread, args=(node,), daemon=True
  )
  thread_ros.start()

  # Jalankan Tkinter GUI di main thread
  try:
    buat_gui()
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
