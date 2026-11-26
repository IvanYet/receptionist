"""Stand-in for the RealSense driver: publish a USB webcam as the color topics.

Publishes /camera/camera/color/image_raw and /camera/camera/color/camera_info
(no depth). Use only for desk tests without the RealSense.

    python -m robo_cup_robot.vision.webcam_camera --camera /dev/video6
"""

import argparse
import math

import cv2
import rclpy
from sensor_msgs.msg import CameraInfo, Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", default="/dev/video6")
    parser.add_argument("--hfov", type=float, default=69.0, help="horizontal field of view, degrees")
    args = parser.parse_args()
    camera = int(args.camera) if args.camera.isdigit() else args.camera
    cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise SystemExit(f"Could not open webcam {args.camera}")

    rclpy.init()
    node = rclpy.create_node("webcam_as_realsense")
    image_pub = node.create_publisher(Image, "/camera/camera/color/image_raw", 10)
    info_pub = node.create_publisher(CameraInfo, "/camera/camera/color/camera_info", 10)
    print(f"Publishing {args.camera} as the RealSense color camera. Ctrl-C to stop.")
    try:
        while rclpy.ok():
            ok, frame = cap.read()
            if not ok:
                print("Webcam frame grab failed")
                break
            height, width = frame.shape[:2]
            stamp = node.get_clock().now().to_msg()

            image = Image()
            image.header.stamp = stamp
            image.header.frame_id = "camera_color_optical_frame"
            image.height, image.width = height, width
            image.encoding = "bgr8"
            image.step = width * 3
            image.data = frame.tobytes()
            image_pub.publish(image)

            fx = width / (2 * math.tan(math.radians(args.hfov) / 2))
            info = CameraInfo()
            info.header = image.header
            info.height, info.width = height, width
            info.k = [fx, 0.0, width / 2.0, 0.0, fx, height / 2.0, 0.0, 0.0, 1.0]
            info_pub.publish(info)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
