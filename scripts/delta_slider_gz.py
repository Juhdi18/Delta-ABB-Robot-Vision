#!/usr/bin/env python3
"""Slider Tkinter (X, Y, Z offset dari home) utk Gazebo: publish geometry_msgs/Point ke /delta_target_offset.
Jalankan bersama:  ros2 launch delta_juhdi gazebo.launch.py mode:=topic"""
import threading
import tkinter as tk
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point

xyz = [0.0, 0.0, 0.0]


class SliderPub(Node):
    def __init__(self):
        super().__init__('delta_slider_gz')
        self.pub = self.create_publisher(Point, '/delta_target_offset', 10)
        self.create_timer(0.02, self.tick)

    def tick(self):
        self.pub.publish(Point(x=xyz[0], y=xyz[1], z=xyz[2]))


def gui():
    root = tk.Tk()
    root.title('Kontrol Posisi Robot Delta (Gazebo)')
    root.geometry('400x260')
    for i, label in enumerate(('Offset X (m):', 'Offset Y (m):', 'Offset Z (m):')):
        fr = tk.Frame(root)
        fr.pack(pady=8)
        tk.Label(fr, text=label, width=10, font=('Arial', 11)).pack(side=tk.LEFT)
        sc = tk.Scale(fr, from_=-0.3, to=0.3, resolution=0.01, orient=tk.HORIZONTAL, length=250,
                      command=lambda v, i=i: xyz.__setitem__(i, float(v)))
        sc.set(0.0)
        sc.pack(side=tk.LEFT)
    root.mainloop()


def main():
    rclpy.init()
    node = SliderPub()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        gui()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
