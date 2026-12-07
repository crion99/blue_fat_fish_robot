#!/usr/bin/env python3
"""把 MaixCAM2（或任意 RTSP / UDP / UVC 视频源）桥接成 ROS 2 相机话题。

发布：
    /camera/image_raw    sensor_msgs/Image       (bgr8)
    /camera/camera_info  sensor_msgs/CameraInfo  (内参：标定文件 or 自动按视场角估算)

这样下游 yolo_target_node / light_detector / pose_aim_node 完全不用改。

用法：
    # A. 不标定：按图像尺寸 + 视场角自动生成内参（能立刻跑，角度可能差几个百分点）
    ros2 run energy_vision camera_bridge --ros-args \
      -p source:=rtsp://192.168.1.100:8554/live -p hfov_deg:=70.0

    # B. 已标定：直接读 camera_calibration 生成的 ost.yaml
    ros2 run energy_vision camera_bridge --ros-args \
      -p source:=rtsp://192.168.1.100:8554/live -p calib_file:=$HOME/ost.yaml

    # C. USB 摄像头 / MaixCAM2 的 UVC 模式（source 写成数字）
    ros2 run energy_vision camera_bridge --ros-args -p source:=0

标定命令（棋盘格 8x6、格子 25mm）：
    ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
      image:=/camera/image_raw camera:=/camera
    # 点 CALIBRATE -> SAVE，得到 ost.yaml，再用 -p calib_file:=<路径>
"""
import math
import os
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def _load_calib(path):
    """读 ROS camera_calibration 的 ost.yaml，返回 (K[9], D[5])。"""
    try:
        import yaml
    except ImportError:
        return None
    try:
        with open(os.path.expanduser(path), encoding='utf-8') as f:
            data = yaml.safe_load(f)
        k = data['camera_matrix']['data']
        d = data['distortion_coefficients']['data']
        return [float(v) for v in k[:9]], [float(v) for v in d[:5]]
    except Exception as exc:  # noqa: BLE001
        print(f'[camera_bridge] 读取标定文件失败: {exc}')
        return None


class CameraBridge(Node):
    def __init__(self):
        super().__init__('camera_bridge')
        self.declare_parameter('source', '0')          # 数字=设备号，其余=URL
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('hfov_deg', 70.0)       # 未标定时用于估算内参
        self.declare_parameter('calib_file', '')       # ost.yaml 路径
        self.declare_parameter('frame_id', 'camera_optical_frame')

        src = str(self.get_parameter('source').value).strip()
        self.source = int(src) if src.isdigit() else src
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = float(self.get_parameter('fps').value)
        self.hfov_deg = float(self.get_parameter('hfov_deg').value)
        self.calib_file = str(self.get_parameter('calib_file').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 10)

        self.calib = _load_calib(self.calib_file) if self.calib_file else None
        self.cap = None
        self._open()

        period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(period, self.on_timer)
        self.get_logger().info(
            f'camera_bridge 启动: source={self.source} '
            f'{self.width}x{self.height} '
            f'{"(已标定)" if self.calib else f"(未标定, hfov={self.hfov_deg}°)"}')

    def _open(self):
        if isinstance(self.source, int):
            self.cap = cv2.VideoCapture(self.source)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        else:
            self.cap = cv2.VideoCapture(self.source, cv2.CAP_FFMPEG)
        if not self.cap.isOpened():
            self.get_logger().warn(f'打不开视频源 {self.source}，1 秒后重试')
            self.cap = None

    def _build_info(self, w, h):
        info = CameraInfo()
        info.header.frame_id = self.frame_id
        info.width = w
        info.height = h
        if self.calib:
            k, d = self.calib
            info.k = k
            info.d = d
            info.distortion_model = 'plumb_bob'
        else:
            # 按水平视场角估算：fx = (w/2) / tan(hfov/2)
            fx = (w / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
            fy = fx
            cx, cy = w / 2.0, h / 2.0
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            info.distortion_model = 'plumb_bob'
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [info.k[0], 0.0, info.k[2], 0.0,
                  0.0, info.k[4], info.k[5], 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def on_timer(self):
        if self.cap is None:
            self._open()
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warn('读帧失败，重连视频源')
            self.cap.release()
            self.cap = None
            time.sleep(0.2)
            return

        now = self.get_clock().now().to_msg()
        h, w = frame.shape[:2]
        img = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
        img.header.stamp = now
        img.header.frame_id = self.frame_id
        self.image_pub.publish(img)

        info = self._build_info(w, h)
        info.header.stamp = now
        self.info_pub.publish(info)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
