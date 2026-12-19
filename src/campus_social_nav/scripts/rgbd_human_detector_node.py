#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-2: Real Sensor Human Detection Node (YOLOv8 / OpenCV RGB-D + 2D LiDAR Fusion)
Detects humans from `/camera/rgb/image_raw` + `/camera/depth/image_raw` using YOLOv8
(if `ultralytics` is installed) or OpenCV HOG fallback, fuses with `/scan` LiDAR clusters,
transforms 3D coordinates into `map` frame via `tf2_ros`, and publishes `/campus_robot/raw_human_detections`.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from campus_social_nav_core.tracking import extract_lidar_person_clusters

try:
    from cv_bridge import CvBridge
    import cv2
    HAS_CV = True
except ImportError:
    HAS_CV = False

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    HAS_YOLO = False


class RGBDAndLidarHumanDetectorNode:
    def __init__(self):
        rospy.init_node("rgbd_human_detector_node", anonymous=False)
        self.model_weights = rospy.get_param("~yolo_weights", "yolov8n.pt")
        self.conf_thresh = rospy.get_param("~confidence_threshold", 0.45)

        self.bridge = CvBridge() if HAS_CV else None
        self.yolo = None
        self.hog = None

        if HAS_YOLO:
            try:
                self.yolo = YOLO(self.model_weights)
                rospy.loginfo("[RGBDHumanDetector] Loaded YOLOv8 model '%s'.", self.model_weights)
            except Exception as exc:
                rospy.logwarn("[RGBDHumanDetector] YOLO load fallback (%s); using OpenCV HOG + LiDAR.", exc)
        else:
            rospy.logwarn(
                "[RGBDHumanDetector] 'ultralytics' is not installed, YOLOv8 is OFF. "
                "Run: pip3 install -r requirements.txt"
            )

        if self.yolo is None and HAS_CV:
            self.hog = cv2.HOGDescriptor()
            self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            rospy.loginfo("[RGBDHumanDetector] Initialized OpenCV HOG + 2D LiDAR fusion mode.")

        self.fx, self.fy, self.cx, self.cy = 525.0, 525.0, 320.0, 240.0
        self.latest_depth = None
        self.static_map = None
        self.lidar_candidates_map = []
        self._last_rgb_proc_sec = 0.0
        self._init_wall_time = rospy.Time.now().to_sec()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.map_sub = rospy.Subscriber("/map", OccupancyGrid, self.map_cb, queue_size=1)
        self.info_sub = rospy.Subscriber("/camera/rgb/camera_info", CameraInfo, self.info_cb, queue_size=1)
        self.depth_sub = rospy.Subscriber("/camera/depth/image_raw", Image, self.depth_cb, queue_size=2)
        self.rgb_sub = rospy.Subscriber("/camera/rgb/image_raw", Image, self.rgb_cb, queue_size=2)
        self.scan_sub = rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=5)

        self.det_pub = rospy.Publisher("/campus_robot/raw_human_detections", PoseArray, queue_size=10)

    def map_cb(self, msg):
        self.static_map = msg

    def _is_static_wall_or_self(self, mx, my, robot_xy):
        if robot_xy is not None and math.hypot(mx - robot_xy[0], my - robot_xy[1]) < 0.42:
            return True
        m = self.static_map
        if m is None or m.info.resolution <= 0:
            return (rospy.Time.now().to_sec() - self._init_wall_time) < 1.5
        res = m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        w, h = m.info.width, m.info.height
        gx = int((mx - ox) / res)
        gy = int((my - oy) / res)
        pad = max(1, int(round(0.25 / res)))
        for dy in range(-pad, pad + 1):
            ry = gy + dy
            if ry < 0 or ry >= h:
                return True
            row_off = ry * w
            for dx in range(-pad, pad + 1):
                rx = gx + dx
                if rx < 0 or rx >= w:
                    return True
                val = m.data[row_off + rx]
                if val >= 50 or val < 0:
                    return True
        return False

    def info_cb(self, msg):
        if len(msg.K) >= 6 and msg.K[0] > 0:
            self.fx, self.cx = msg.K[0], msg.K[2]
            self.fy, self.cy = msg.K[4], msg.K[5]

    def depth_cb(self, msg):
        if self.bridge is not None:
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def _transform_xy_to_map(self, x_src, y_src, source_frame):
        try:
            trans = self.tf_buffer.lookup_transform("map", source_frame, rospy.Time(0), rospy.Duration(0.08))
            tx = trans.transform.translation.x
            ty = trans.transform.translation.y
            q = trans.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            mx = tx + math.cos(yaw) * x_src - math.sin(yaw) * y_src
            my = ty + math.sin(yaw) * x_src + math.cos(yaw) * y_src
            return mx, my
        except Exception:
            return None

    def scan_cb(self, msg):
        robot_xy = self._transform_xy_to_map(0.0, 0.0, "base_footprint")
        local_clusters = extract_lidar_person_clusters(msg.ranges, msg.angle_min, msg.angle_increment)
        mapped = []
        for lx, ly in local_clusters:
            pt = self._transform_xy_to_map(lx, ly, msg.header.frame_id or "base_scan")
            if pt is not None and not self._is_static_wall_or_self(pt[0], pt[1], robot_xy):
                mapped.append(pt)
        self.lidar_candidates_map = mapped
        # If no camera frames arrive, still publish LiDAR person detections
        if self.latest_depth is None:
            self._publish_detections(mapped)

    def rgb_cb(self, msg):
        if self.bridge is None or self.latest_depth is None:
            return
        now_sec = rospy.Time.now().to_sec()
        if now_sec - self._last_rgb_proc_sec < 0.20:
            return
        self._last_rgb_proc_sec = now_sec
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        boxes = []

        if self.yolo is not None:
            results = self.yolo(bgr, classes=[0], conf=self.conf_thresh, verbose=False)
            for res in results:
                for b in res.boxes.xyxy.cpu().numpy():
                    boxes.append((int(b[0]), int(b[1]), int(b[2]), int(b[3])))
        elif self.hog is not None:
            rects, _ = self.hog.detectMultiScale(bgr, winStride=(8, 8), padding=(8, 8), scale=1.05)
            for x, y, w, h in rects:
                boxes.append((int(x), int(y), int(x + w), int(y + h)))

        robot_xy = self._transform_xy_to_map(0.0, 0.0, "base_footprint")
        fused_xy = list(self.lidar_candidates_map)
        h_img, w_img = self.latest_depth.shape[:2]

        for x1, y1, x2, y2 in boxes:
            u = max(0, min(w_img - 1, (x1 + x2) // 2))
            v = max(0, min(h_img - 1, (y1 + y2) // 2))
            z_raw = float(self.latest_depth[v, u])
            if math.isnan(z_raw) or z_raw <= 0.35 or z_raw > 8.5:
                continue
            # Optical frame (X right, Y down, Z forward) -> camera base link (x_fwd = Z, y_left = -X)
            x_cam = z_raw
            y_cam = -((u - self.cx) * z_raw / self.fx)
            pt_map = self._transform_xy_to_map(x_cam, y_cam, "rgbd_camera_link")
            if pt_map is not None and not self._is_static_wall_or_self(pt_map[0], pt_map[1], robot_xy):
                # Merge if within 0.55m of an existing LiDAR cluster
                if not any(math.hypot(pt_map[0] - ex, pt_map[1] - ey) < 0.55 for ex, ey in fused_xy):
                    fused_xy.append(pt_map)

        self._publish_detections(fused_xy)

    def _publish_detections(self, xy_list):
        pa = PoseArray()
        pa.header.stamp = rospy.Time.now()
        pa.header.frame_id = "map"
        for mx, my in xy_list:
            p = Pose()
            p.position.x = mx
            p.position.y = my
            p.orientation = Quaternion(w=1.0)
            pa.poses.append(p)
        self.det_pub.publish(pa)


if __name__ == "__main__":
    try:
        RGBDAndLidarHumanDetectorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
