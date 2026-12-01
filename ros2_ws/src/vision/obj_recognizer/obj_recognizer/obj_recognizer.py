import rclpy
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from pumas_vision_msgs.srv import RecognizeObject, RecognizeObjects
from ament_index_python.packages import get_package_share_directory
import cv2
import numpy
import os
from ultralytics import YOLO

NAME = "Romero Soto Raymundo"

class ObjRecognizerNode(Node):
    def recognize_object(self, img_bgr, img_xyz, obj_name, header):
        results = self.model(img_bgr, verbose=False)

        # Publica la imagen con los recuadros y etiquetas de YOLO
        annotated = results[0].plot()
        out_msg = Image()
        out_msg.header = header
        out_msg.height, out_msg.width, _ = annotated.shape
        out_msg.encoding = 'bgr8'
        out_msg.step = out_msg.width * 3
        out_msg.data = annotated.tobytes()
        self.pub_yolo_img.publish(out_msg)

        best_match = None
        best_conf = -1.0

        for r in results:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                cls_name = r.names[cls_id]
                conf = float(box.conf[0])
                self.get_logger().info(f'YOLO saw: {cls_name} ({conf:.2f})')

                if (obj_name == "" or cls_name.lower() == obj_name.lower()) and conf > best_conf:
                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                    best_conf = conf
                    best_match = (cls_name, conf, x1, y1, x2, y2)

        if best_match is None:
            self.get_logger().info(f'Object "{obj_name}" not found.')
            return None

        cls_name, conf, x1, y1, x2, y2 = best_match
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)

        h, w, _ = img_xyz.shape
        patch = img_xyz[max(0, cy - 5):min(h, cy + 5), max(0, cx - 5):min(w, cx + 5)]
        valid = patch[numpy.isfinite(patch).all(axis=2)]

        if len(valid) > 0:
            cloud_x, cloud_y, cloud_z = numpy.mean(valid, axis=0)
        else:
            cloud_x, cloud_y, cloud_z = 0.0, 0.0, 0.0

        return {
            "id": cls_name,
            "confidence": conf,
            "x": x1,
            "y": y1,
            "width": x2 - x1,
            "height": y2 - y1,
            "cloud_x": float(cloud_x),
            "cloud_y": float(cloud_y),
            "cloud_z": float(cloud_z),
        }

    def callback_recognize_object(self, req, res):
        self.get_logger().info(f'Trying to recognize {req.id}')
        self.get_logger().info("Waiting for image and point cloud...")
        success_img, msg_img = wait_for_message(Image, self, '/camera/color/image_raw', time_to_wait=1.0)
        success_cloud, msg_cloud = wait_for_message(PointCloud2, self, '/camera/depth/points', time_to_wait=1.0)
        if not success_img or not success_cloud:
            self.get_logger().info("Cannot get topics from camera")
            return res

        img_rgb = numpy.array(msg_img.data, dtype=numpy.uint8).reshape((msg_img.height, msg_img.width, 3))
        img_bgr = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)
        xyz_array = read_points_numpy(msg_cloud, field_names=['x', 'y', 'z'], skip_nans=False)
        xyz_array = xyz_array.reshape((msg_cloud.height, msg_cloud.width, 3))

        detected = self.recognize_object(img_bgr, xyz_array, req.id, msg_img.header)
        if detected is not None:
            res.obj.header = msg_img.header
            res.obj.id = detected["id"]
            res.obj.category = detected["id"]
            res.obj.confidence = detected["confidence"]
            res.obj.x = detected["x"]
            res.obj.y = detected["y"]
            res.obj.width = detected["width"]
            res.obj.height = detected["height"]
            res.obj.pose.position.x = detected["cloud_x"]
            res.obj.pose.position.y = detected["cloud_y"]
            res.obj.pose.position.z = detected["cloud_z"]

        return res

    def callback_recognize_objects(self, req, res):
        self.get_logger().info('Trying to recognize objects')
        return res

    def __init__(self):
        super().__init__("obj_recognizer")
        self.get_logger().info("INITIALIZING OBJECT RECOGNIZER WITH YOLO - " + NAME)
        model_path = os.path.join(get_package_share_directory("obj_recognizer"), "models", "yolov8n.pt")
        self.declare_parameter('model_path', model_path)
        self.get_logger().info(f'Initializing yolo model from path :{model_path}')
        self.model = YOLO(model_path)
        self.model.to('cpu')
        self.get_logger().info("Model initialized succesfully")
        self.pub_yolo_img = self.create_publisher(Image, '/vision/yolo_image', 10)
        self.srv_recog_obj = self.create_service(RecognizeObject, '/vision/recognize_object', self.callback_recognize_object)
        self.srv_recog_objs = self.create_service(RecognizeObjects, '/vision/recognize_objects', self.callback_recognize_objects)

def main(args=None):
    rclpy.init(args=args)
    n = ObjRecognizerNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
