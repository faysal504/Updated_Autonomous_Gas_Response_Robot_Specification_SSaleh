#!/usr/bin/env python3
"""QR-code detector for the arm camera (M5.9 N, decision D-016).

In this phase the gas-shutoff button carries a QR code. This node finds every QR code in the
camera image, reads its text and measures where the code is (3D position and facing direction)
from its four corners and its known printed size (OpenCV solvePnP, method IPPE_SQUARE).
The code whose text equals `target_text` is the goal; codes with other texts are decoys.

Subscribes:
  /camera/image_raw      sensor_msgs/Image (rgb8 or bgr8 or mono8)
  /camera/camera_info    sensor_msgs/CameraInfo (intrinsics K, distortion D)
Publishes:
  /qr/target_pose        geometry_msgs/PoseStamped, frame = camera frame, stamp = image stamp:
                         centre of the target code; orientation like the Gazebo plate model:
                         x out of the wall (towards the camera), y left, z up
  /qr/detections         std_msgs/String, JSON list of every code read in one image:
                         [{"text", "target", "x", "y", "z", "distance", "nx", "ny", "nz",
                         "side_px"}, ...] (camera frame, metres; n = unit normal out of the
                         wall; side_px = code side in pixels); "[]" when nothing was read
  /qr/markers            visualization_msgs/MarkerArray for RViz (green = target, red = decoy)
  /qr/image_annotated    sensor_msgs/Image: the camera image with the codes outlined (RViz)

Parameters:
  target_text   "gas emergency button"   text of the goal code (compared without case and
                                         surrounding spaces)
  qr_size       0.15     side of the black-and-white code without its white border [m]
  min_side_px   20.0     ignore codes smaller than this in the image (too far to measure)
  annotate      true     publish /qr/image_annotated
  max_rate      4.0      images read per second at most (0 = every image)
  decoder       wechat   wechat = OpenCV's WeChat QR reader (without its optional CNN files);
                         opencv = OpenCV's QRCodeDetector. In the simulation at 640 x 480 the
                         WeChat reader read the 0.15 m code up to 2.0 m away, QRCodeDetector
                         only up to about 1.0 m (M5.9 N, test_results/qr_button)

Decoding: the OpenCV of Ubuntu 22.04 (4.5.4) finds QR codes but cannot read them (built without
the QR decoder library). This node therefore uses the pip package
opencv-contrib-python-headless 4.7.0.72, kept apart in ~/.venvs/qr/lib (environment variable
QR_PYTHON_LIB to change the folder). No cv_bridge: images are converted with NumPy, so only one
OpenCV is loaded in this process.
  python3 -m pip install --no-deps --target ~/.venvs/qr/lib opencv-contrib-python-headless==4.7.0.72
"""

import json
import math
import os
import sys
import time
from collections import Counter

_LIB = os.path.expanduser(os.environ.get('QR_PYTHON_LIB', '~/.venvs/qr/lib'))
if os.path.isdir(os.path.join(_LIB, 'cv2')):
    sys.path.insert(0, _LIB)
import cv2  # noqa: E402  (must come after the path change above)
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402


def quaternion_from_matrix(m):
    """(x, y, z, w) of a 3x3 rotation matrix."""
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s,
                0.25 * s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return tuple(q)


class QrDetector(Node):
    def __init__(self):
        super().__init__('qr_detector')
        self.target_text = self.declare_parameter('target_text', 'gas emergency button').value
        self.qr_size = float(self.declare_parameter('qr_size', 0.15).value)
        self.min_side_px = float(self.declare_parameter('min_side_px', 20.0).value)
        self.annotate = bool(self.declare_parameter('annotate', True).value)
        self.decoder_name = self.declare_parameter('decoder', 'wechat').value
        self.max_rate = float(self.declare_parameter('max_rate', 4.0).value)
        self.last_done = 0.0
        if self.decoder_name not in ('wechat', 'opencv'):
            raise ValueError(f'decoder "{self.decoder_name}": use wechat or opencv')

        h = self.qr_size / 2.0
        # corner order required by IPPE_SQUARE; the image corners come from OpenCV in the order
        # top-left, top-right, bottom-right, bottom-left of the code. Code frame: x right, y up,
        # z out of the code towards the camera.
        self.object_points = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)
        # plate frame (x out of the wall, y left, z up) from the code frame: x_p = z_c,
        # y_p = x_c (the viewer's right is the plate's left), z_p = y_c
        self.code_to_plate = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=np.float64).T

        self.detector = cv2.QRCodeDetector()
        self.wechat = cv2.wechat_qrcode_WeChatQRCode() if self.decoder_name == 'wechat' else None
        self.K = None
        self.D = None

        self.pub_target = self.create_publisher(PoseStamped, 'qr/target_pose', 10)
        self.pub_all = self.create_publisher(String, 'qr/detections', 10)
        self.pub_markers = self.create_publisher(MarkerArray, 'qr/markers', 10)
        self.pub_image = self.create_publisher(Image, 'qr/image_annotated', 2)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        # depth 1: always the newest image (reading is slower than the camera)
        self.create_subscription(Image, 'camera/image_raw', self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.frames = 0
        self.seen = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'OpenCV {cv2.__version__} ({os.path.dirname(cv2.__file__)}), decoder '
            f'{self.decoder_name}; target text '
            f'"{self.target_text}", code size {self.qr_size} m')

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def report(self):
        self.get_logger().info(f'{self.frames} images in 10 s, target read in {self.seen}')
        self.frames = 0
        self.seen = 0

    @staticmethod
    def to_array(msg):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ('rgb8', 'bgr8'):
            img = data.reshape(msg.height, msg.step)[:, :msg.width * 3]
            img = img.reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
        if msg.encoding == 'mono8':
            img = data.reshape(msg.height, msg.step)[:, :msg.width]
            return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        raise ValueError(f'image encoding {msg.encoding} not supported')

    def read_codes(self, gray, max_codes=6):
        """(text, 4 corners) of every code read; corners: top-left, top-right, bottom-right,
        bottom-left of the code (both readers give this order).

        WeChat reader (OpenCV 4.7, without its CNN files): with several codes in one image it
        returns the right texts but the SAME corners for all of them (found in M5.9 N: the
        robot measured the decoy 0.6 m beside the target). So the codes are taken one at a
        time: with one result its corners are right; with several, the area of the first
        corners is painted white and the image read again - the text that disappeared belongs
        to those corners. Repeat until nothing more is read (WeChat sometimes finds more codes
        once one is painted out)."""
        if self.wechat is not None:
            img = gray.copy()
            found = []
            texts, corners = self.wechat.detectAndDecode(img)
            for _ in range(max_codes):
                if not texts:
                    break
                quad = np.asarray(corners[0], dtype=np.float32).reshape(4, 2)
                centre = quad.mean(axis=0)
                cv2.fillConvexPoly(img, (centre + (quad - centre) * 1.15).astype(np.int32), 255)
                rest, rest_corners = self.wechat.detectAndDecode(img)
                if len(texts) == 1:
                    found.append((texts[0], quad))
                else:
                    gone = Counter(texts) - Counter(rest)
                    if sum(gone.values()) == 1:
                        found.append((next(iter(gone)), quad))
                    # else: not sure which text the corners belong to - not used
                texts, corners = rest, rest_corners
            return found
        ok, texts, corners, _ = self.detector.detectAndDecodeMulti(gray)
        if not ok or corners is None:
            return []
        return list(zip(texts, corners))

    def is_target(self, text):
        return text.strip().lower() == self.target_text.strip().lower()

    def on_image(self, msg):
        if self.K is None:
            return
        now = time.monotonic()
        if self.max_rate > 0 and now - self.last_done < 1.0 / self.max_rate:
            return
        self.last_done = now
        self.frames += 1
        try:
            bgr = self.to_array(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found = []
        for text, pts in self.read_codes(gray):
            if not text:
                continue            # a code was seen but could not be read
            pts = np.asarray(pts, dtype=np.float64).reshape(4, 2)
            side = float(np.mean(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)))
            if side < self.min_side_px:
                continue
            good, rvec, tvec = cv2.solvePnP(self.object_points, pts, self.K, self.D,
                                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not good:
                continue
            rot, _ = cv2.Rodrigues(rvec)
            t = tvec.ravel()
            if t[2] <= 0:
                continue
            found.append({'text': text, 'target': self.is_target(text), 'pts': pts,
                          'R': rot @ self.code_to_plate, 't': t, 'side_px': side})

        header = msg.header
        for f in found:
            if f['target']:
                self.seen += 1
                pose = PoseStamped()
                pose.header = header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                    float(v) for v in f['t'])
                q = quaternion_from_matrix(f['R'])
                (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                 pose.pose.orientation.w) = q
                self.pub_target.publish(pose)
                break                    # one target per image (the first one read)

        self.pub_all.publish(String(data=json.dumps([
            {'text': f['text'], 'target': f['target'],
             'x': round(float(f['t'][0]), 4), 'y': round(float(f['t'][1]), 4),
             'z': round(float(f['t'][2]), 4),
             'distance': round(float(np.linalg.norm(f['t'])), 4),
             'nx': round(float(f['R'][0, 0]), 4), 'ny': round(float(f['R'][1, 0]), 4),
             'nz': round(float(f['R'][2, 0]), 4),
             'side_px': round(f['side_px'], 1)} for f in found])))
        self.publish_markers(header, found)
        if self.annotate:
            self.publish_annotated(header, bgr, found)

    def publish_markers(self, header, found):
        arr = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, f in enumerate(found):
            q = quaternion_from_matrix(f['R'])
            for kind in ('plate', 'label'):
                m = Marker()
                m.header = header
                m.ns = 'qr_' + kind
                m.id = i
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in f['t'])
                m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, \
                    m.pose.orientation.w = q
                m.color.a = 1.0
                if f['target']:
                    m.color.g = 1.0
                else:
                    m.color.r = 1.0
                if kind == 'plate':
                    m.type = Marker.CUBE
                    m.scale.x, m.scale.y, m.scale.z = 0.01, self.qr_size, self.qr_size
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.text = f['text']
                    m.scale.z = 0.06
                    m.pose.position.y -= self.qr_size     # above the code (camera y is down)
                arr.markers.append(m)
        self.pub_markers.publish(arr)

    def publish_annotated(self, header, bgr, found):
        img = bgr.copy()
        for f in found:
            colour = (0, 200, 0) if f['target'] else (0, 0, 255)
            pts = f['pts'].astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, colour, 2)
            x, y = int(f['pts'][0][0]), int(f['pts'][0][1]) - 8
            label = f"{f['text']}  {np.linalg.norm(f['t']):.2f} m"
            cv2.putText(img, label, (x, max(y, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 2)
        out = Image()
        out.header = header
        out.height, out.width = img.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = img.tobytes()
        self.pub_image.publish(out)


def main():
    rclpy.init()
    node = QrDetector()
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
