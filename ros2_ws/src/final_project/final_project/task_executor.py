import json
import math
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, Quaternion

from pumas_vision_msgs.srv import RecognizeObject


# ============================================================
# LOCATIONS
# Coordinates in map frame: x, y, yaw
# ============================================================

LOCATIONS = {
    'la sala': (0.0, 0.0, 0.0),
    'la cocina': (7.0, -4.0, 0.0),
    'el dormitorio': (-4.0, 1.0, 0.0),
    'el comedor': (5.0, 0.0, 0.0)
}


class TaskExecutor(Node):

    def __init__(self):

        super().__init__('task_executor')

        # ----------------------------------------------------
        # Publishers
        # ----------------------------------------------------

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )

        self.tts_pub = self.create_publisher(
            String,
            '/tts_query',
            10
        )

        # ----------------------------------------------------
        # Subscribers
        # ----------------------------------------------------

        self.action_sub = self.create_subscription(
            String,
            '/robot/action_request',
            self.action_callback,
            10
        )

        self.navigation_sub = self.create_subscription(
            Bool,
            '/navigation/goal_reached',
            self.navigation_callback,
            10
        )

        # ----------------------------------------------------
        # Service clients
        # ----------------------------------------------------

        self.vision_client = self.create_client(
            RecognizeObject,
            '/vision/recognize_object'
        )

        # ----------------------------------------------------
        # Execution state
        # ----------------------------------------------------

        self.navigation_active = False
        self.navigation_start_time = None

        self.navigation_timeout = 120.0

        self.current_action = None

        self.get_logger().info(
            'TASK EXECUTOR INITIALIZED'
        )

    # ========================================================
    # NATURAL LANGUAGE RESPONSE
    # ========================================================

    def speak(self, text):

        msg = String()
        msg.data = text

        self.tts_pub.publish(msg)

        self.get_logger().info(
            f'ROBOT: {text}'
        )

    # ========================================================
    # ACTION RECEIVER
    # ========================================================

    def action_callback(self, msg):

        if self.navigation_active:

            self.speak(
                'Actualmente estoy ejecutando otra tarea. '
                'Espera a que termine.'
            )

            return

        try:

            command = json.loads(msg.data)

        except json.JSONDecodeError:

            self.speak(
                'No pude interpretar correctamente la orden.'
            )

            return

        action = command.get('action', '').upper()

        self.get_logger().info(
            f'Received action: {action}'
        )

        if action == 'NAVIGATE':

            self.navigate(command)

        elif action == 'DETECT_OBJECT':

            self.detect_object(command)

        elif action == 'MANIPULATE':

            self.manipulate(command)

        elif action == 'ANSWER':

            answer = command.get(
                'response',
                'No tengo información para responder.'
            )

            self.speak(answer)

        elif action == 'UNSUPPORTED':

            response = command.get(
                'response',
                'No puedo realizar esa tarea.'
            )

            self.speak(response)

        else:

            self.speak(
                'No reconozco la acción solicitada.'
            )

    # ========================================================
    # NAVIGATION
    # ========================================================

    def navigate(self, command):

        location = command.get(
            'location',
            ''
        ).lower().strip()

        if location not in LOCATIONS:

            self.speak(
                f'No conozco la ubicación {location}. '
                'No puedo realizar esa navegación.'
            )

            return

        x, y, yaw = LOCATIONS[location]

        pose = PoseStamped()

        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0

        pose.pose.orientation = self.yaw_to_quaternion(yaw)

        self.navigation_active = True
        self.navigation_start_time = time.monotonic()

        self.current_action = 'NAVIGATE'

        self.speak(
            f'Voy a navegar hacia {location}.'
        )

        self.goal_pub.publish(pose)

        self.get_logger().info(
            f'Navigation goal: x={x}, y={y}, yaw={yaw}'
        )

        self.create_timer(
            1.0,
            self.check_navigation_timeout
        )

    def yaw_to_quaternion(self, yaw):

        q = Quaternion()

        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)

        return q

    def navigation_callback(self, msg):

        if not self.navigation_active:
            return

        if msg.data:

            self.navigation_active = False
            self.navigation_start_time = None

            self.current_action = None

            self.speak(
                'He llegado a mi destino.'
            )

            self.get_logger().info(
                'Navigation completed successfully.'
            )

    def check_navigation_timeout(self):

        if not self.navigation_active:
            return

        elapsed = (
            time.monotonic() -
            self.navigation_start_time
        )

        if elapsed > self.navigation_timeout:

            self.navigation_active = False
            self.navigation_start_time = None

            self.current_action = None

            self.speak(
                'No pude completar la navegación '
                'dentro del tiempo establecido.'
            )

            self.get_logger().warning(
                'Navigation timeout.'
            )

    # ========================================================
    # OBJECT RECOGNITION
    # ========================================================

    def detect_object(self, command):

        object_name = command.get(
            'object',
            ''
        ).strip()

        if not object_name:

            self.speak(
                'Necesito que me indiques qué objeto debo buscar.'
            )

            return

        if not self.vision_client.wait_for_service(
            timeout_sec=2.0
        ):

            self.speak(
                'El sistema de reconocimiento visual '
                'no está disponible.'
            )

            return

        request = RecognizeObject.Request()

        request.id = object_name

        self.speak(
            f'Voy a buscar {object_name}.'
        )

        future = self.vision_client.call_async(request)

        future.add_done_callback(
            lambda result: self.vision_callback(
                result,
                object_name
            )
        )

    def vision_callback(self, future, object_name):

        try:

            response = future.result()

        except Exception as error:

            self.get_logger().error(
                f'Vision service error: {error}'
            )

            self.speak(
                'Ocurrió un error durante el reconocimiento visual.'
            )

            return

        obj = response.obj

        if not obj.id:

            self.speak(
                f'No pude encontrar {object_name}.'
            )

            return

        confidence = obj.confidence

        x = obj.pose.position.x
        y = obj.pose.position.y
        z = obj.pose.position.z

        self.get_logger().info(
            f'Object detected: {obj.id}'
        )

        self.get_logger().info(
            f'Confidence: {confidence:.2f}'
        )

        self.get_logger().info(
            f'Camera coordinates: x={x:.3f}, '
            f'y={y:.3f}, z={z:.3f}'
        )

        self.speak(
            f'He encontrado {obj.id} '
            f'con una confianza de {confidence:.2f}.'
        )

    # ========================================================
    # MANIPULATION
    # ========================================================

    def manipulate(self, command):

        self.get_logger().warning(
            'Manipulation interface not connected yet.'
        )

        self.speak(
            'Todavía no tengo configurada la ejecución '
            'del manipulador para esta orden.'
        )


def main(args=None):

    rclpy.init(args=args)

    node = TaskExecutor()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()