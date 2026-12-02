#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cv_bridge import CvBridge
import cv2
import numpy as np


def nothing(x):
    pass


class MultiColorObjectTracker(Node):
    def __init__(self):
        super().__init__('multi_color_object_tracker')

        # ── Parameter ROS 2 ───────────────────────────────────────────────────
        self.declare_parameter('image_topic', '/hand_camera/image_raw')
        self.declare_parameter('continuous',   False)  # False = hanya proses saat service dipanggil
        self.declare_parameter('show_sliders', False)
        self.declare_parameter('show_mask',    False)
        self.declare_parameter('show_camera',  True)
        self.declare_parameter('min_area',     500)
        self.declare_parameter('pick_z',       0.05)

        topic_name        = self.get_parameter('image_topic').get_parameter_value().string_value
        self.continuous   = self.get_parameter('continuous').get_parameter_value().bool_value
        self.show_sliders = self.get_parameter('show_sliders').get_parameter_value().bool_value
        self.show_mask    = self.get_parameter('show_mask').get_parameter_value().bool_value
        self.show_camera  = self.get_parameter('show_camera').get_parameter_value().bool_value
        self.min_area     = self.get_parameter('min_area').get_parameter_value().integer_value
        self.pick_z       = self.get_parameter('pick_z').get_parameter_value().double_value

        # ── Publisher, Subscriber & Service ───────────────────────────────────
        self.pub_all_objects = self.create_publisher(PoseArray, '/all_detected_objects', 10)
        self.pub_labels      = self.create_publisher(String,    '/all_detected_labels',  10)

        self.bridge = CvBridge()
        self.latest_msg = None

        self.create_subscription(Image, topic_name, self.image_callback, 10)
        self.create_service(Trigger, '/getpos_vision/capture', self.capture_service_cb)

        # ── Kalibrasi Homografi 2D ────────────────────────────────────────────
        # Urutan: [Kiri-Bawah, Kanan-Bawah, Kanan-Atas, Kiri-Atas]
        CALIBRATION_POINTS = [
            ("cube_1_9_red",   [109, 432], [-0.23,  0.35]),
            ("cube_1_1_green", [579, 432], [-0.23, -0.21]),
            ("cube_9_1_green", [579,  29], [ 0.25, -0.21]),
            ("cube_9_9_red",   [109,  29], [ 0.25,  0.35]),
        ]

        pts_pixel = np.array([pt[1] for pt in CALIBRATION_POINTS], dtype=np.float32)
        pts_world = np.array([pt[2] for pt in CALIBRATION_POINTS], dtype=np.float32)
        self.H_matrix, _ = cv2.findHomography(pts_pixel, pts_world)

        # ── Definisi warna HSV ────────────────────────────────────────────────
        self.colors = [
            {'name': 'Merah', 'lower': [  0, 120,  70], 'upper': [ 10, 255, 255], 'bgr': (  0,   0, 255)},
            {'name': 'Hijau', 'lower': [ 36, 100,  70], 'upper': [ 86, 255, 255], 'bgr': (  0, 255,   0)},
            {'name': 'Biru',  'lower': [ 94, 120,  70], 'upper': [126, 255, 255], 'bgr': (255,   0,   0)},
        ]

        self.active_color_idx = 0
        self.trackbar_window  = 'Color Calibration'

        if self.show_sliders:
            cv2.namedWindow(self.trackbar_window)
            cv2.createTrackbar('Color (0-2)', self.trackbar_window, 0, 2, self.on_color_select)
            init = self.colors[0]
            cv2.createTrackbar('H Min', self.trackbar_window, init['lower'][0], 179, nothing)
            cv2.createTrackbar('S Min', self.trackbar_window, init['lower'][1], 255, nothing)
            cv2.createTrackbar('V Min', self.trackbar_window, init['lower'][2], 255, nothing)
            cv2.createTrackbar('H Max', self.trackbar_window, init['upper'][0], 179, nothing)
            cv2.createTrackbar('S Max', self.trackbar_window, init['upper'][1], 255, nothing)
            cv2.createTrackbar('V Max', self.trackbar_window, init['upper'][2], 255, nothing)

        # ── State internal: hasil rekaman terakhir ────────────────────────────
        self.detected_objects = {}

        self.get_logger().info(
            f'Node aktif | Topic: {topic_name} | Continuous: {self.continuous} | '
            f'Service: /getpos_vision/capture'
        )

    # ── Helper: konversi piksel → meter via homografi ─────────────────────────
    def pixel_to_meter(self, cx, cy):
        pixel_pt = np.array([[[cx, cy]]], dtype=np.float32)
        world_pt = cv2.perspectiveTransform(pixel_pt, self.H_matrix)
        return float(world_pt[0][0][0]), float(world_pt[0][0][1])

    # ── Callback trackbar ganti warna aktif ───────────────────────────────────
    def on_color_select(self, idx):
        self.active_color_idx = idx
        sel = self.colors[idx]
        cv2.setTrackbarPos('H Min', self.trackbar_window, sel['lower'][0])
        cv2.setTrackbarPos('S Min', self.trackbar_window, sel['lower'][1])
        cv2.setTrackbarPos('V Min', self.trackbar_window, sel['lower'][2])
        cv2.setTrackbarPos('H Max', self.trackbar_window, sel['upper'][0])
        cv2.setTrackbarPos('S Max', self.trackbar_window, sel['upper'][1])
        cv2.setTrackbarPos('V Max', self.trackbar_window, sel['upper'][2])

    # ── Callback kamera: hanya simpan frame mentah jika continuous=False ─────
    def image_callback(self, msg):
        self.latest_msg = msg
        if self.continuous or self.show_sliders:
            self.process_frame(msg)

    # ── Service 1-shot: rekam & deteksi HANYA saat dipanggil ─────────────────
    def capture_service_cb(self, request, response):
        if self.latest_msg is None:
            response.success = False
            response.message = 'Belum ada gambar masuk dari kamera.'
            self.get_logger().warn(response.message)
            return response

        labels_list = self.process_frame(self.latest_msg)
        if labels_list is None:
            response.success = False
            response.message = 'Gagal memproses gambar.'
            return response

        response.success = True
        response.message = json.dumps(labels_list, ensure_ascii=False)
        return response

    # ── Proses deteksi OpenCV untuk 1 frame ───────────────────────────────────
    def process_frame(self, msg):
        try:
            cv_image  = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

            if self.show_sliders:
                idx = cv2.getTrackbarPos('Color (0-2)', self.trackbar_window)
                self.colors[idx]['lower'] = [
                    cv2.getTrackbarPos('H Min', self.trackbar_window),
                    cv2.getTrackbarPos('S Min', self.trackbar_window),
                    cv2.getTrackbarPos('V Min', self.trackbar_window),
                ]
                self.colors[idx]['upper'] = [
                    cv2.getTrackbarPos('H Max', self.trackbar_window),
                    cv2.getTrackbarPos('S Max', self.trackbar_window),
                    cv2.getTrackbarPos('V Max', self.trackbar_window),
                ]
            else:
                idx = self.active_color_idx


            kernel      = np.ones((5, 5), np.uint8)
            active_mask = None

            poses_msg = PoseArray()
            poses_msg.header.stamp    = self.get_clock().now().to_msg()
            poses_msg.header.frame_id = 'world'
            labels_list = []
            self.detected_objects.clear()

            for i, color in enumerate(self.colors):
                lower = np.array(color['lower'])
                upper = np.array(color['upper'])

                mask = cv2.inRange(hsv_image, lower, upper)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

                if i == idx:
                    active_mask = mask

                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                valid_contours = [c for c in contours if cv2.contourArea(c) > self.min_area]
                valid_contours = sorted(valid_contours, key=lambda c: cv2.boundingRect(c)[0])

                for obj_idx, cnt in enumerate(valid_contours, start=1):
                    M = cv2.moments(cnt)
                    if M['m00'] == 0:
                        continue

                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])

                    wx, wy = self.pixel_to_meter(cx, cy)
                    wz     = self.pick_z

                    obj_label = f"{color['name']} #{obj_idx}"

                    self.detected_objects[obj_label] = {
                        'x': float(wx), 'y': float(wy), 'z': float(wz),
                        'pixel': (cx, cy),
                    }

                    p = Pose()
                    p.position.x = float(wx)
                    p.position.y = float(wy)
                    p.position.z = float(wz)
                    poses_msg.poses.append(p)

                    labels_list.append({
                        'label': obj_label,
                        'color': color['name'],
                        'index': obj_idx,
                        'x': float(wx), 'y': float(wy), 'z': float(wz),
                    })

                    if self.show_camera:
                        x, y, w, h = cv2.boundingRect(cnt)
                        cv2.rectangle(cv_image, (x, y), (x + w, y + h), color['bgr'], 2)
                        cv2.circle(cv_image, (cx, cy), 5, color['bgr'], -1)
                        cv2.putText(cv_image, obj_label,
                                    (x - 10, y - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color['bgr'], 2)
                        cv2.putText(cv_image, f"({wx:.2f}, {wy:.2f}m)",
                                    (x - 10, y - 8),  cv2.FONT_HERSHEY_SIMPLEX, 0.45, color['bgr'], 2)

                    self.get_logger().info(
                        f"[{obj_label}] Px:({cx}, {cy}) -> "
                        f"World: X={wx:.3f}m, Y={wy:.3f}m, Z={wz:.3f}m"
                    )

            self.pub_all_objects.publish(poses_msg)

            label_msg      = String()
            label_msg.data = json.dumps(labels_list, ensure_ascii=False)
            self.pub_labels.publish(label_msg)

            self.get_logger().info(f"Rekam 1x selesai: terdeteksi {len(self.detected_objects)} objek.")

            if self.show_camera:
                cv2.imshow('Deteksi Multi-Objek & Koordinat (Meter)', cv_image)
            if self.show_mask and active_mask is not None:
                cv2.imshow('Mask Aktif', active_mask)
            if self.show_sliders or self.show_camera or self.show_mask:
                cv2.waitKey(1)

            return labels_list

        except Exception as e:
            self.get_logger().error(f'Gagal memproses gambar: {e}')
            return None


def main(args=None):
    rclpy.init(args=args)
    node = MultiColorObjectTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
