import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import Image, PointCloud2, JointState
from sensor_msgs_py.point_cloud2 import read_points_numpy
from geometry_msgs.msg import Vector3
from pumas_vision_msgs.srv import RecognizeObject, RecognizeObjects
from pumas_vision_msgs.msg import VisionObject
from ament_index_python.packages import get_package_share_directory
import cv2
import numpy
import os
from ultralytics import YOLO

NAME = "Baños Reyes"

class ObjRecognizerNode(Node):
    # ------------------------------------------------------------------ #
    #  Conversions
    # ------------------------------------------------------------------ #
    def msg_to_bgr(self, msg):
        img = numpy.frombuffer(bytes(msg.data), dtype=numpy.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding.lower() == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img

    def cloud_to_xyz(self, msg):
        xyz = read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=False)
        return xyz.reshape((msg.height, msg.width, 3))

    def array_to_msg(self, array, encoding):
        array = numpy.ascontiguousarray(array)
        msg = Image()
        msg.height, msg.width = array.shape[0], array.shape[1]
        msg.encoding = encoding
        msg.is_bigendian = 0
        msg.step = int(array.strides[0])
        msg.data = array.tobytes()
        return msg

    def get_camera_data(self, req):
        """Uses the image and point cloud that come in the request. If the request does not
        carry them (empty messages), it takes them from the camera topics."""
        if req.img_bgr.height > 0 and req.cloud.height > 0:
            return self.msg_to_bgr(req.img_bgr), self.cloud_to_xyz(req.cloud), req.cloud.header
        self.get_logger().info("Request without image/cloud. Waiting for camera topics...")
        success_img,   msg_img   = wait_for_message(Image, self, '/camera/color/image_raw', time_to_wait=0.5)
        success_cloud, msg_cloud = wait_for_message(PointCloud2, self, '/camera/depth/points', time_to_wait=0.5)
        if not success_img or not success_cloud:
            self.get_logger().info("Cannot get topics from camera")
            return None, None, None
        return self.msg_to_bgr(msg_img), self.cloud_to_xyz(msg_cloud), msg_cloud.header

    # ------------------------------------------------------------------ #
    #  Detection
    # ------------------------------------------------------------------ #
    def detect(self, img_bgr):
        h, w = img_bgr.shape[:2]

        result = self.model(img_bgr, verbose=False)[0]

        detections = []

        for box in result.boxes:
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

            x1, x2 = int(numpy.clip(x1, 0, w - 1)), int(numpy.clip(x2, 0, w - 1))
            y1, y2 = int(numpy.clip(y1, 0, h - 1)), int(numpy.clip(y2, 0, h - 1))

            if x2 <= x1 or y2 <= y1:
                continue

            detections.append({
                'name': result.names[int(box.cls[0])],
                'conf': float(box.conf[0]),
                'bbox': (x1, y1, x2, y2)
            })

        return detections

    def centroid_3d(self, img_xyz, bbox):
        """3D position (camera frame) of an object given its bounding box.
        Uses the median of the valid points in the central part of the bbox,
        which is robust to NaNs and to background points near the borders."""
        x1, y1, x2, y2 = bbox
        h, w = img_xyz.shape[:2]
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        dx, dy = max((x2 - x1) // 4, 1), max((y2 - y1) // 4, 1)
        roi = img_xyz[max(cy - dy, 0):min(cy + dy, h), max(cx - dx, 0):min(cx + dx, w)].reshape(-1, 3)
        roi = roi[numpy.isfinite(roi).all(axis=1)]
        if len(roi) == 0:
            return None
        return numpy.median(roi, axis=0)

    def detection_to_result(self, det, img_xyz):
        x1, y1, x2, y2 = det['bbox']
        img_x, img_y = (x1 + x2) // 2, (y1 + y2) // 2
        p = self.centroid_3d(img_xyz, det['bbox'])
        if p is None:
            return None
        return {'name': det['name'], 'conf': det['conf'], 'bbox': det['bbox'],
                'img_x': img_x, 'img_y': img_y,
                'cloud_x': float(p[0]), 'cloud_y': float(p[1]), 'cloud_z': float(p[2])}

    def recognize_object(self, img_bgr, img_xyz, obj_name):
        """Returns the best (highest confidence) detection of obj_name with its 3D position,
        or None if the object is not found. If obj_name is empty or 'all', any class is accepted."""
        wanted = obj_name.strip().lower()
        best = None
        for det in self.detect(img_bgr):
            if wanted not in ('', 'all') and det['name'].lower() != wanted:
                continue
            r = self.detection_to_result(det, img_xyz)
            if r is not None and (best is None or r['conf'] > best['conf']):
                best = r
        if best is None:
            self.get_logger().info(f'Object "{obj_name}" not found')
        else:
            self.get_logger().info(
                f"Found {best['name']} ({best['conf']:.2f}) at pixel ({best['img_x']},{best['img_y']}) "
                f"xyz=({best['cloud_x']:.3f},{best['cloud_y']:.3f},{best['cloud_z']:.3f})")
        return best

    def recognize_objects(self, img_bgr, img_xyz):
        """Returns all the detections that have a valid 3D position."""
        results = []
        for det in self.detect(img_bgr):
            r = self.detection_to_result(det, img_xyz)
            if r is not None:
                results.append(r)
        self.get_logger().info(f'Found {len(results)} objects')
        return results

    # ------------------------------------------------------------------ #
    #  VisionObject
    # ------------------------------------------------------------------ #
    def to_vision_object(self, r, img_bgr, img_xyz, header):
        """Builds a pumas_vision_msgs/VisionObject from a detection result."""
        x1, y1, x2, y2 = r['bbox']
        obj = VisionObject()
        obj.header = header
        obj.id = r['name']
        obj.confidence = r['conf']
        obj.x, obj.y = int(x1), int(y1)
        obj.width, obj.height = int(x2 - x1), int(y2 - y1)
        obj.pose.position.x = r['cloud_x']
        obj.pose.position.y = r['cloud_y']
        obj.pose.position.z = r['cloud_z']
        obj.pose.orientation.w = 1.0
        # Image crop and (rectangular) mask of the object
        crop = img_bgr[y1:y2, x1:x2]
        obj.image = self.array_to_msg(crop, 'bgr8')
        mask = numpy.zeros(img_bgr.shape[:2], dtype=numpy.uint8)
        mask[y1:y2, x1:x2] = 255
        obj.obj_mask = self.array_to_msg(mask, 'mono8')
        # Size and bounding box in meters (5th-95th percentile to ignore outliers)
        pts = img_xyz[y1:y2, x1:x2].reshape(-1, 3)
        pts = pts[numpy.isfinite(pts).all(axis=1)]
        if len(pts) > 0:
            lo, hi = numpy.percentile(pts, 5, axis=0), numpy.percentile(pts, 95, axis=0)
            obj.size = Vector3(x=float(hi[0] - lo[0]), y=float(hi[1] - lo[1]), z=float(hi[2] - lo[2]))
            obj.bounding_box = [Vector3(x=float(lo[0]), y=float(lo[1]), z=float(lo[2])),
                                Vector3(x=float(hi[0]), y=float(hi[1]), z=float(hi[2]))]
        # Mean color of the object
        b, g, rr = crop.reshape(-1, 3).mean(axis=0)
        obj.color_rgba.r, obj.color_rgba.g, obj.color_rgba.b = float(rr) / 255.0, float(g) / 255.0, float(b) / 255.0
        obj.color_rgba.a = 1.0
        return obj

    # ------------------------------------------------------------------ #
    #  Service callbacks
    # ------------------------------------------------------------------ #
    def callback_recognize_object(self, req, res):
        self.get_logger().info(f'Trying to recognize {req.id}')
        img_bgr, img_xyz, header = self.get_camera_data(req)
        if img_bgr is None:
            return res
        r = self.recognize_object(img_bgr, img_xyz, req.id)
        if r is None:
            return res  # res.obj.id is empty when the object was not found
        res.obj = self.to_vision_object(r, img_bgr, img_xyz, header)
        return res

    def callback_recognize_objects(self, req, res):
        self.get_logger().info(f'Trying to recognize objects')
        img_bgr, img_xyz, header = self.get_camera_data(req)
        if img_bgr is None:
            return res
        for r in self.recognize_objects(img_bgr, img_xyz):
            res.objs.append(self.to_vision_object(r, img_bgr, img_xyz, header))
        return res

    # ------------------------------------------------------------------ #
    #  Live view
    # ------------------------------------------------------------------ #
    def callback_image(self, msg):
        # Solo guarda el último frame; la inferencia se hace en el timer
        self.latest_img = msg

    def live_view_step(self):
        if self.latest_img is None:
            return
        msg, self.latest_img = self.latest_img, None
        img_bgr = self.msg_to_bgr(msg)
        result = self.model(img_bgr, verbose=False)[0]
        cv2.imshow("YOLO Object Recognition", result.plot())
        cv2.waitKey(1)

    def __init__(self):
        super().__init__("obj_recognizer")
        self.get_logger().info("INITIALIZING OBJECT RECOGNIZER WITH YOLO - " + NAME)
        model_path = os.path.join(get_package_share_directory("obj_recognizer"), "models", "yolov8n.pt")
        self.declare_parameter('model_path', model_path)
        self.get_logger().info(f'Initializing yolo model from path :{model_path}')
        self.model = YOLO(model_path)
        self.model.to('cpu')
        self.get_logger().info("Model initialized succesfully")
        self.srv_recog_obj  = self.create_service(RecognizeObject,  '/vision/recognize_object',  self.callback_recognize_object)
        self.srv_recog_objs = self.create_service(RecognizeObjects, '/vision/recognize_objects', self.callback_recognize_objects)

        # Live view: muestra los cuadros de YOLO en tiempo real
        self.declare_parameter('live_view', True)
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.latest_img = None
        if self.get_parameter('live_view').value:
            self.sub_img = self.create_subscription(
                Image, self.get_parameter('image_topic').value,
                self.callback_image, qos_profile_sensor_data)
            self.timer_view = self.create_timer(0.1, self.live_view_step)  # máx. ~10 FPS

def main(args=None):
    rclpy.init(args=args)
    n = ObjRecognizerNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()