#
# MOBILE ROBOTS - FI-UNAM, 2027-1
# FINAL PROJECT - Voice commander
#
# Receives natural language commands (Whisper -> /sp_rec/recognized),
# interprets them (nlu.py, optionally Ollama as fallback) and executes them
# using the nodes developed during the course:
#   - Navigation:    /path_planning/plan_path (A*), /goal_pose -> pure_pursuit,
#                    /navigation/goal_reached
#   - Vision:        /vision/recognize_object, /vision/recognize_objects (YOLO)
#   - Manipulation:  /manipulation/ik_pose2pose, /xarm6_traj_controller/joint_trajectory
#   - Speech:        /tts_query (Piper)
# If the robot cannot execute an order, it explains why, using speech.
#
import os
import re
import array
import math
import json
import time
import queue
import difflib
import threading
from datetime import datetime

import numpy
import yaml
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, Bool, ColorRGBA
from geometry_msgs.msg import PoseStamped, Twist, Point, Vector3
from sensor_msgs.msg import JointState, Image
from nav_msgs.msg import Path
from nav_msgs.srv import GetPlan
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray
from manip_msgs.srv import InverseKinematicsPose2Pose
from pumas_vision_msgs.srv import RecognizeObject, RecognizeObjects
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from ament_index_python.packages import get_package_share_directory

from final_project.nlu import NLU, Intent, normalize

try:
    import cv2
except ImportError:
    cv2 = None
try:
    import requests
except ImportError:
    requests = None

NAME = "Baños Reyes Renata"
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
USER_LOCATIONS_FILE = os.path.expanduser('~/.ros/final_project_locations.yaml')
DAYS = ['lunes', 'martes', 'miércoles', 'jueves', 'viernes', 'sábado', 'domingo']
MONTHS = ['enero', 'febrero', 'marzo', 'abril', 'mayo', 'junio', 'julio', 'agosto',
          'septiembre', 'octubre', 'noviembre', 'diciembre']


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def spoken_name(key):
    return key.replace('_', ' ')


def join_es(items):
    items = list(items)
    if not items:
        return ''
    if len(items) == 1:
        return items[0]
    return ', '.join(items[:-1]) + ' y ' + items[-1]


class SrtLogger:
    """Writes the dialog as a .srt subtitle file (times relative to node start)."""
    def __init__(self, folder):
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(folder, 'dialogo_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.srt')
        self.t0 = time.time()
        self.counter = 0
        self.lock = threading.Lock()

    @staticmethod
    def _fmt(t):
        ms = int(round(t * 1000))
        h, ms = divmod(ms, 3600000)
        m, ms = divmod(ms, 60000)
        s, ms = divmod(ms, 1000)
        return '%02d:%02d:%02d,%03d' % (h, m, s, ms)

    def add(self, text, duration=3.0):
        with self.lock:
            self.counter += 1
            start = time.time() - self.t0
            with open(self.path, 'a') as f:
                f.write('%d\n%s --> %s\n%s\n\n' % (self.counter, self._fmt(start),
                                                    self._fmt(start + duration), text))


class VoiceCommanderNode(Node):
    def __init__(self):
        super().__init__('voice_commander')
        self.get_logger().info('INITIALIZING VOICE COMMANDER NODE - ' + NAME)
        self.cb = ReentrantCallbackGroup()

        default_kb = os.path.join(get_package_share_directory('final_project'), 'config', 'knowledge.yaml')
        self.declare_parameter('knowledge_file', default_kb)
        self.declare_parameter('use_llm', True)            # Ollama for open questions / unknown orders
        self.declare_parameter('llm_model', 'llama3')
        self.declare_parameter('llm_url', 'http://localhost:11434/api/chat')
        self.declare_parameter('wake_word', '')             # e.g. 'robot'. Empty = disabled
        self.declare_parameter('tts_chars_per_sec', 14.0)   # to estimate how long the robot speaks
        self.declare_parameter('nav_timeout', 180.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('arm_base_frame', 'link_base')
        self.declare_parameter('object_frame', 'diff_base_with_xarm/link6/cameradepth')
        self.declare_parameter('vision_pose', 'navegacion')
        self.declare_parameter('reach_offset', 0.08)        # stop this far before the object [m]
        self.declare_parameter('log_folder', os.path.expanduser('~/final_project_logs'))

        kb_file = self.get_parameter('knowledge_file').value
        with open(kb_file) as f:
            self.kb = yaml.safe_load(f)
        self._load_user_locations()
        self.nlu = NLU(self.kb)
        self.robot_name = self.kb.get('robot_name', 'Lira')
        self.get_logger().info('Knowledge base loaded from ' + kb_file + ' with places: ' +
                               str(list(self.kb['locations'].keys())))

        # State
        self.cmd_queue = queue.Queue()
        self.busy = False
        self.mute_until = 0.0
        self.last_said = ''
        self.goal_reached = threading.Event()
        self.arm_q = [0.0] * 6
        self.last_image = None
        self.last_seen = []
        self.last_object = None
        self.last_text = ''
        self.current_place = 'inicio'
        self.dialog = ['', '']
        self.srt = SrtLogger(self.get_parameter('log_folder').value)

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publishers
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_tts = self.create_publisher(String, '/tts_query', 1)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.pub_traj = self.create_publisher(JointTrajectory, '/xarm6_traj_controller/joint_trajectory', 1)
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 1)
        self.pub_dialog = self.create_publisher(String, '/final_project/dialog', 10)
        self.pub_hri_marker = self.create_publisher(Marker, '/final_project/hri_text', 1)
        self.pub_places = self.create_publisher(MarkerArray, '/final_project/places', latched)
        self.pub_obj_markers = self.create_publisher(MarkerArray, '/final_project/objects', 1)
        self.pub_detections = self.create_publisher(Image, '/final_project/detections', 1)
        self.pub_planned = self.create_publisher(Path, '/final_project/planned_path', latched)

        # Subscribers
        self.create_subscription(String, '/sp_rec/recognized', self.callback_recognized, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, '/final_project/text_command', self.callback_text_command, 10,
                                 callback_group=self.cb)
        self.create_subscription(Bool, '/navigation/goal_reached', self.callback_goal_reached, 10,
                                 callback_group=self.cb)
        self.create_subscription(JointState, '/joint_states', self.callback_joint_states, 10,
                                 callback_group=self.cb)
        self.create_subscription(Image, '/camera/color/image_raw', self.callback_image, 1,
                                 callback_group=self.cb)

        # Service clients
        self.clt_plan = self.create_client(GetPlan, '/path_planning/plan_path', callback_group=self.cb)
        self.clt_ik = self.create_client(InverseKinematicsPose2Pose, '/manipulation/ik_pose2pose',
                                         callback_group=self.cb)
        self.clt_recog_obj = self.create_client(RecognizeObject, '/vision/recognize_object',
                                                callback_group=self.cb)
        self.clt_recog_objs = self.create_client(RecognizeObjects, '/vision/recognize_objects',
                                                 callback_group=self.cb)

        self.create_timer(1.0, self.publish_hri_marker, callback_group=self.cb)
        self.publish_place_markers()
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker.start()

    # =====================================================================
    #  Names for speech
    # =====================================================================
    def place_name(self, key):
        return self.kb['locations'].get(key, {}).get('name', spoken_name(key))

    def to_place(self, key):
        """'a la cocina' / 'al balcón'"""
        n = self.place_name(key)
        return 'al ' + n[3:] if n.startswith('el ') else 'a ' + n

    def obj_name(self, key):
        return self.kb['objects'].get(key, {}).get('name', spoken_name(key))

    def to_obj(self, key):
        n = self.obj_name(key)
        return 'al ' + n[3:] if n.startswith('el ') else 'a ' + n

    # =====================================================================
    #  Callbacks
    # =====================================================================
    def callback_recognized(self, msg):
        text = msg.data.strip()
        if not text:
            return
        if time.time() < self.mute_until:
            self.get_logger().info('Ignoring (robot is speaking): ' + text)
            return
        if self.last_said and difflib.SequenceMatcher(None, normalize(text), normalize(self.last_said)).ratio() > 0.6:
            self.get_logger().info('Ignoring echo of my own voice: ' + text)
            return
        wake = normalize(self.get_parameter('wake_word').value)
        if wake:
            if not normalize(text).startswith(wake):
                return
            text = text[len(wake):].lstrip(' ,.')
        if self.busy:
            self.get_logger().info('Busy, ignoring: ' + text)
            return
        self.cmd_queue.put(text)

    def callback_text_command(self, msg):
        # Same as voice, useful for tests: ros2 topic pub --once /final_project/text_command std_msgs/msg/String "data: 've a la cocina'"
        if msg.data.strip():
            self.cmd_queue.put(msg.data.strip())

    def callback_goal_reached(self, msg):
        if msg.data:
            self.goal_reached.set()

    def callback_joint_states(self, msg):
        for i, j in enumerate(ARM_JOINTS):
            if j in msg.name:
                self.arm_q[i] = msg.position[msg.name.index(j)]

    def callback_image(self, msg):
        self.last_image = msg

    # =====================================================================
    #  Speech and dialog
    # =====================================================================
    def say(self, text, wait=True):
        self.get_logger().info('ROBOT SAYS: ' + text)
        self.last_said = text
        duration = len(text) / self.get_parameter('tts_chars_per_sec').value + 1.0
        self.mute_until = time.time() + duration + 2.5
        self.pub_tts.publish(String(data=text))
        self.pub_dialog.publish(String(data='Robot: ' + text))
        self.dialog[1] = 'Robot: ' + text
        self.srt.add('Robot: ' + text, duration)
        if wait:
            time.sleep(duration)

    def log_event(self, text):
        self.get_logger().info('[EVENT] ' + text)
        self.pub_dialog.publish(String(data='[' + text + ']'))
        self.srt.add('[' + text + ']', 3.0)

    def publish_hri_marker(self):
        m = Marker()
        m.header.frame_id = self.get_parameter('robot_frame').value
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'hri', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.z = 1.8
        m.pose.orientation.w = 1.0
        m.scale.z = 0.22
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m.text = self.wrap(self.dialog[0]) + '\n' + self.wrap(self.dialog[1])
        self.pub_hri_marker.publish(m)

    @staticmethod
    def wrap(text, width=45):
        words, lines, line = text.split(), [], ''
        for w in words:
            if len(line) + len(w) > width:
                lines.append(line)
                line = ''
            line += w + ' '
        lines.append(line)
        return '\n'.join(lines[:4])

    # =====================================================================
    #  Main loop
    # =====================================================================
    def worker_loop(self):
        time.sleep(3.0)
        self.say('Hola, soy ' + self.robot_name + '. Estoy lista para recibir órdenes.')
        while rclpy.ok():
            try:
                text = self.cmd_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            self.busy = True
            try:
                self.process_sentence(text)
            except Exception as e:
                self.get_logger().error('Error executing command: ' + repr(e))
                self.say('Ocurrió un error mientras ejecutaba la orden.')
            self.busy = False

    def original_words(self, normalized):
        """Recovers accents of a normalized fragment (e.g. 'bano' -> 'baño') from the user's sentence."""
        words = re.findall(r'\w+', self.last_text.lower())
        n = len(normalized.split())
        for i in range(len(words) - n + 1):
            candidate = ' '.join(words[i:i + n])
            if normalize(candidate) == normalized:
                return candidate
        return normalized

    def process_sentence(self, text):
        self.last_text = text
        self.get_logger().info('USER SAYS: ' + text)
        self.dialog = ['Usuario: ' + text, '']
        self.pub_dialog.publish(String(data='Usuario: ' + text))
        self.srt.add('Usuario: ' + text, 3.0)
        intents = self.nlu.parse(text)
        if len(intents) == 1 and intents[0].action == 'unknown':
            llm_intent = self.llm_interpret(text)
            if llm_intent is not None:
                intents = [llm_intent]
        if len(intents) > 1:
            self.say('Entendido, voy a hacer ' + str(len(intents)) + ' tareas en orden.')
        for intent in intents:
            self.get_logger().info('Intent: ' + str(intent))
            ok = self.execute(intent)
            if not ok and len(intents) > 1:
                self.say('Como no pude completar ese paso, cancelo el resto de la orden.')
                break

    def execute(self, it: Intent):
        a = it.action
        if a == 'navigate':
            return self.do_navigate(it.place)
        if a == 'distance':
            return self.do_distance(it.place)
        if a == 'recognize':
            return self.do_recognize_all()
        if a == 'find':
            return self.do_find(it.obj, it.place)
        if a == 'reach':
            return self.do_reach(it.obj)
        if a == 'arm':
            return self.do_arm_pose(it.pose)
        if a == 'wave':
            return self.do_wave()
        if a == 'question':
            return self.do_question(it)
        if a == 'remember':
            return self.do_remember(it.unknown_word)
        if a == 'impossible':
            self.log_event('Orden imposible')
            self.say(it.reply)
            return False
        if a == 'unknown_place':
            places = join_es(self.place_name(k) for k in self.kb['locations'])
            what = ('el lugar ' + self.original_words(it.unknown_word)) if it.unknown_word else 'ese lugar'
            self.say('No puedo ir ahí porque no conozco ' + what + '. Los lugares que conozco son: ' + places + '.')
            return False
        if a == 'unknown_object':
            what = ('el objeto ' + self.original_words(it.unknown_word)) if it.unknown_word else 'ese objeto'
            objs = join_es(self.obj_name(k) for k in list(self.kb['objects'])[:8])
            self.say('No conozco ' + what + ', así que no puedo reconocerlo. Puedo reconocer, por ejemplo: ' + objs + '.')
            return False
        if a == 'unknown_pose':
            poses = join_es(spoken_name(k) for k in self.kb['arm_poses'])
            self.say('No entendí a qué posición mover el brazo. Puedo ponerlo en: ' + poses + '.')
            return False
        self.say('Lo siento, no entendí la orden o no es algo que yo pueda hacer.')
        return False

    # =====================================================================
    #  Helpers: services, tf, arm
    # =====================================================================
    def call_service(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Service not available: ' + client.srv_name)
            return None
        future = client.call_async(request)
        t0 = time.time()
        while not future.done() and time.time() - t0 < timeout and rclpy.ok():
            time.sleep(0.02)
        if not future.done():
            future.cancel()
            self.get_logger().warn('Timeout calling ' + client.srv_name)
            return None
        return future.result()

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value,
                                                self.get_parameter('robot_frame').value, rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y, quaternion_to_yaw(t.transform.rotation)
        except TransformException as ex:
            self.get_logger().warn('Cannot get robot pose: ' + str(ex))
            return None

    def transform_point(self, x, y, z, from_frame, to_frame):
        try:
            t = self.tf_buffer.lookup_transform(to_frame, from_frame, rclpy.time.Time(),
                                                timeout=Duration(seconds=1.0))
        except TransformException as ex:
            self.get_logger().warn('Cannot transform point: ' + str(ex))
            return None
        q = t.transform.rotation
        R = numpy.array([
            [1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w),     2*(q.x*q.z + q.y*q.w)],
            [2*(q.x*q.y + q.z*q.w),     1 - 2*(q.x*q.x + q.z*q.z), 2*(q.y*q.z - q.x*q.w)],
            [2*(q.x*q.z - q.y*q.w),     2*(q.y*q.z + q.x*q.w),     1 - 2*(q.x*q.x + q.y*q.y)]])
        tr = t.transform.translation
        return R.dot(numpy.array([x, y, z])) + numpy.array([tr.x, tr.y, tr.z])

    def move_arm(self, q, wait=True):
        max_delta = max(abs(a - b) for a, b in zip(q, self.arm_q))
        duration = 1.0 + 1.0 * max_delta
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start.sec = int(duration)
        p.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        msg.points.append(p)
        self.pub_traj.publish(msg)
        if wait:
            time.sleep(duration + 0.5)
        return duration

    def arm_in_pose(self, q, tol=0.1):
        return all(abs(a - b) < tol for a, b in zip(q, self.arm_q))

    def put_arm_in_vision_pose(self):
        q = self.kb['arm_poses'][self.get_parameter('vision_pose').value]['q']
        if not self.arm_in_pose(q):
            self.move_arm(q)

    # =====================================================================
    #  Skill: navigation
    # =====================================================================
    def plan_path(self, place):
        loc = self.kb['locations'][place]
        pose = self.get_robot_pose()
        if pose is None:
            return None, 'No sé en dónde estoy, mi localización no está disponible.'
        req = GetPlan.Request()
        req.start.header.frame_id = req.goal.header.frame_id = 'map'
        req.start.pose.position.x, req.start.pose.position.y = pose[0], pose[1]
        req.goal.pose.position.x, req.goal.pose.position.y = float(loc['x']), float(loc['y'])
        resp = self.call_service(self.clt_plan, req, timeout=30.0)
        if resp is None:
            return None, 'El planeador de rutas no está disponible.'
        if len(resp.plan.poses) < 2:
            if math.hypot(pose[0] - loc['x'], pose[1] - loc['y']) < 0.3:
                return resp.plan, ''
            return None, 'No encontré una ruta libre de obstáculos hacia ' + self.place_name(place) + '.'
        self.pub_planned.publish(resp.plan)
        return resp.plan, ''

    @staticmethod
    def path_length(path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))

    def do_distance(self, place):
        path, error = self.plan_path(place)
        if path is None:
            self.say(error)
            return False
        length = self.path_length(path)
        self.log_event('A*: ruta a %s de %.1f m con %d puntos' % (spoken_name(place), length, len(path.poses)))
        self.say('Planeé una ruta hacia %s. Mide aproximadamente %.1f metros. '
                 'Puedes verla en RViz.' % (self.place_name(place), length))
        return True

    def do_navigate(self, place):
        loc = self.kb['locations'][place]
        pose = self.get_robot_pose()
        if pose and math.hypot(pose[0] - loc['x'], pose[1] - loc['y']) < 0.3:
            self.say('Ya estoy en ' + self.place_name(place) + '.')
            self.current_place = place
            return True
        self.say('Voy ' + self.to_place(place) + '.', wait=False)
        self.put_arm_in_vision_pose()   # arm folded and camera looking forward while moving
        path, error = self.plan_path(place)
        if path is None:
            self.say('No puedo ir ' + self.to_place(place) + '. ' + error)
            return False
        length = self.path_length(path)
        self.log_event('A*: ruta a %s de %.1f m con %d puntos' % (spoken_name(place), length, len(path.poses)))
        self.say('Ruta planeada de %.1f metros. En camino.' % length, wait=False)

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = float(loc['x']), float(loc['y'])
        goal.pose.orientation.z, goal.pose.orientation.w = yaw_to_quaternion(float(loc.get('yaw', 0.0)))
        self.goal_reached.clear()
        self.pub_goal.publish(goal)

        timeout = self.get_parameter('nav_timeout').value
        if not self.goal_reached.wait(timeout):
            self.pub_cmd_vel.publish(Twist())
            self.say('No pude llegar ' + self.to_place(place) + ' en el tiempo esperado.')
            return False
        self.current_place = place
        self.log_event('Meta alcanzada: ' + spoken_name(place))
        self.say('Llegué ' + self.to_place(place) + '.')
        return True

    def do_remember(self, name):
        name = normalize(name).replace(' ', '_')
        pose = self.get_robot_pose()
        if not name:
            self.say('No entendí el nombre del lugar.')
            return False
        if pose is None:
            self.say('No puedo guardar el lugar porque no conozco mi posición.')
            return False
        value = {'x': round(pose[0], 2), 'y': round(pose[1], 2), 'yaw': round(pose[2], 2),
                 'aliases': [name.replace('_', ' ')]}
        if name in self.kb['locations']:
            value['aliases'] = self.kb['locations'][name].get('aliases', value['aliases'])
        self.nlu.add_location(name, value)
        saved = {}
        if os.path.exists(USER_LOCATIONS_FILE):
            with open(USER_LOCATIONS_FILE) as f:
                saved = yaml.safe_load(f) or {}
        saved[name] = value
        os.makedirs(os.path.dirname(USER_LOCATIONS_FILE), exist_ok=True)
        with open(USER_LOCATIONS_FILE, 'w') as f:
            yaml.safe_dump(saved, f, allow_unicode=True)
        self.publish_place_markers()
        self.say('Listo, guardé este lugar como ' + spoken_name(name) + '.')
        return True

    def _load_user_locations(self):
        if os.path.exists(USER_LOCATIONS_FILE):
            with open(USER_LOCATIONS_FILE) as f:
                saved = yaml.safe_load(f) or {}
            for k, v in saved.items():
                old = self.kb['locations'].get(k, {})
                if 'aliases' in old:
                    v['aliases'] = old['aliases']
                self.kb['locations'][k] = v
            self.get_logger().info('Loaded user locations from ' + USER_LOCATIONS_FILE)

    def publish_place_markers(self):
        arr = MarkerArray()
        for i, (k, v) in enumerate(self.kb['locations'].items()):
            for j, (mtype, z, scale) in enumerate([(Marker.ARROW, 0.05, Vector3(x=0.4, y=0.08, z=0.08)),
                                                   (Marker.TEXT_VIEW_FACING, 0.5, Vector3(z=0.25))]):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns, m.id, m.type, m.action = 'places', 2 * i + j, mtype, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(v['x']), float(v['y']), z
                m.pose.orientation.z, m.pose.orientation.w = yaw_to_quaternion(float(v.get('yaw', 0.0)))
                m.scale = scale
                m.color = ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0)
                m.text = spoken_name(k)
                arr.markers.append(m)
        self.pub_places.publish(arr)

    # =====================================================================
    #  Skill: object recognition
    # =====================================================================
    def yolo_to_object(self, yolo_id):
        yolo_id = yolo_id.lower()
        for k, v in self.kb['objects'].items():
            if yolo_id in [y.lower() for y in v.get('yolo', [])] or yolo_id == k:
                return k
        return None

    def recognize_object(self, obj_key):
        """Returns the VisionObject found or None."""
        for yolo_id in self.kb['objects'][obj_key].get('yolo', [obj_key]):
            req = RecognizeObject.Request()
            req.id = yolo_id
            resp = self.call_service(self.clt_recog_obj, req, timeout=10.0)
            if resp is None:
                return 'unavailable'
            if resp.obj.id == yolo_id or (resp.obj.id and resp.obj.confidence > 0):
                return resp.obj
        return None

    def do_recognize_all(self):
        self.put_arm_in_vision_pose()
        self.say('Déjame ver.', wait=False)
        resp = self.call_service(self.clt_recog_objs, RecognizeObjects.Request(), timeout=10.0)
        if resp is None:
            self.say('Mi sistema de visión no está disponible en este momento.')
            return False
        objs = [o for o in resp.objs if o.id]
        if not objs:
            self.say('No reconozco ningún objeto frente a mí.')
            return False
        self.show_detections(objs)
        names = []
        for o in objs:
            key = self.yolo_to_object(o.id)
            n = self.obj_name(key) if key else o.id
            if n not in names:
                names.append(n)
        self.last_seen = names
        self.log_event('YOLO: ' + ', '.join('%s (%.0f%%)' % (o.id, 100 * o.confidence) for o in objs))
        self.say('Veo ' + str(len(objs)) + (' objeto: ' if len(objs) == 1 else ' objetos: ') + join_es(names) + '.')
        return True

    def do_find(self, obj_key, place=None, announce=True):
        obj_info = self.kb['objects'][obj_key]
        # Go to where the object is supposed to be, if a place was given or if it is known
        target_place = place or obj_info.get('location')
        if place and place != self.current_place:
            if not self.do_navigate(place):
                return False
        self.put_arm_in_vision_pose()
        if announce:
            self.say('Buscando ' + self.obj_name(obj_key) + '.', wait=False)
        obj = self.recognize_object(obj_key)
        if obj == 'unavailable':
            self.say('Mi sistema de visión no está disponible en este momento.')
            return False
        if obj is None:
            msg = 'No veo ' + self.obj_name(obj_key) + ' desde aquí.'
            if target_place and target_place != self.current_place:
                msg += ' Normalmente está en ' + self.place_name(target_place) + '. Pídeme que vaya allá.'
            self.say(msg)
            return False
        self.show_detections([obj])
        self.last_seen = [self.obj_name(obj_key)]
        p = obj.pose.position
        dist = math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z)
        self.log_event('Objeto reconocido: %s (%s, %.0f%%) a %.2f m' % (spoken_name(obj_key), obj.id,
                                                                       100 * obj.confidence, dist))
        if dist > 0.01:
            self.say('Encontré %s, está a %.1f metros de mi cámara.' % (self.obj_name(obj_key), dist))
        else:
            self.say('Encontré ' + self.obj_name(obj_key) + '.')
        self.last_object = obj
        return True

    def show_detections(self, objs):
        try:
            self._show_detections(objs)
        except Exception as e:
            self.get_logger().warn('Cannot publish detections: ' + repr(e))

    def _show_detections(self, objs):
        # Markers in 3D
        arr = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL
        arr.markers.append(m)
        default_frame = self.get_parameter('object_frame').value
        for i, o in enumerate(objs):
            frame = o.header.frame_id if o.header.frame_id else default_frame
            key = self.yolo_to_object(o.id)
            for j, (mtype, dz) in enumerate([(Marker.SPHERE, 0.0), (Marker.TEXT_VIEW_FACING, 0.0)]):
                m = Marker()
                m.header.frame_id = frame
                m.ns, m.id, m.type, m.action = 'objects', 2 * i + j, mtype, Marker.ADD
                m.pose.position = o.pose.position
                m.pose.orientation.w = 1.0
                if mtype == Marker.SPHERE:
                    m.scale = Vector3(x=0.08, y=0.08, z=0.08)
                    m.color = ColorRGBA(r=0.0, g=1.0, b=0.2, a=0.9)
                else:
                    m.pose.position = Point(x=o.pose.position.x, y=o.pose.position.y - 0.12,
                                            z=o.pose.position.z)
                    m.scale.z = 0.08
                    m.color = ColorRGBA(r=0.0, g=1.0, b=0.2, a=1.0)
                    m.text = spoken_name(key) if key else o.id
                arr.markers.append(m)
        self.pub_obj_markers.publish(arr)

        # Image with bounding boxes
        img_msg = self.last_image
        if cv2 is None or img_msg is None:
            return
        img = numpy.frombuffer(bytes(img_msg.data), dtype=numpy.uint8)
        img = img.reshape((img_msg.height, img_msg.width, -1)).copy()
        for o in objs:
            if o.width <= 0 or o.height <= 0:
                continue
            key = self.yolo_to_object(o.id)
            label = '%s %.0f%%' % (spoken_name(key) if key else o.id, 100 * o.confidence)
            cv2.rectangle(img, (o.x, o.y), (o.x + o.width, o.y + o.height), (0, 255, 0), 2)
            cv2.putText(img, label, (o.x, max(15, o.y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        out = Image()
        out.header = img_msg.header
        out.height, out.width, out.encoding = img_msg.height, img_msg.width, img_msg.encoding
        out.step = img_msg.width * img.shape[2]
        out.data = array.array('B', img.tobytes())
        self.pub_detections.publish(out)

    # =====================================================================
    #  Skill: manipulator
    # =====================================================================
    def do_arm_pose(self, pose_key):
        q = self.kb['arm_poses'][pose_key]['q']
        self.say('Moviendo el brazo ' + self.kb['arm_poses'][pose_key].get('name', spoken_name(pose_key)) + '.', wait=False)
        self.log_event('Brazo -> ' + spoken_name(pose_key) + ' q=' + str(q))
        self.move_arm(q)
        self.say('Listo.')
        return True

    def do_wave(self):
        self.say('¡Hola! Te saludo.', wait=False)
        for q in self.kb.get('wave_sequence', []):
            self.move_arm(q)
        self.put_arm_in_vision_pose()
        return True

    def do_reach(self, obj_key):
        if not self.do_find(obj_key, announce=True):
            return False
        obj = self.last_object
        frame = obj.header.frame_id if obj.header.frame_id else self.get_parameter('object_frame').value
        p = obj.pose.position
        target = self.transform_point(p.x, p.y, p.z, frame, self.get_parameter('arm_base_frame').value)
        if target is None:
            self.say('No pude calcular la posición del objeto respecto a mi brazo.')
            return False
        x, y, z = target
        horizontal = math.hypot(x, y)
        offset = self.get_parameter('reach_offset').value
        if horizontal > offset:   # stop a few centimeters before the object
            x, y = x * (horizontal - offset) / horizontal, y * (horizontal - offset) / horizontal
        self.log_event('Objeto respecto a la base del brazo: x=%.2f y=%.2f z=%.2f' % (x, y, z))
        auto_yaw = math.atan2(y, x)
        for rpy in self.kb.get('reach_orientations', [[0.0, 1.5708, 'auto']]):
            roll, pitch, yaw = [auto_yaw if v == 'auto' else float(v) for v in rpy]
            req = InverseKinematicsPose2Pose.Request()
            req.x, req.y, req.z = float(x), float(y), float(z)
            req.roll, req.pitch, req.yaw = roll, pitch, yaw
            req.initial_guess = [float(v) for v in self.arm_q]
            resp = self.call_service(self.clt_ik, req, timeout=15.0)
            if resp is None:
                self.say('El servicio de cinemática inversa no está disponible.')
                return False
            if len(resp.q) >= 6:
                q = list(resp.q)[:6]
                self.log_event('IK resuelta q=[' + ', '.join('%.2f' % v for v in q) + ']')
                self.say('Acercando la mano ' + self.to_obj(obj_key) + '.', wait=False)
                self.move_arm(q)
                self.say('Listo, mi mano está junto ' + self.to_obj(obj_key) + '.')
                return True
        self.log_event('IK sin solución para x=%.2f y=%.2f z=%.2f' % (x, y, z))
        self.say('Veo %s, pero está a %.1f metros de la base de mi brazo y no puedo alcanzarlo. '
                 'Necesito acercarme más.' % (self.obj_name(obj_key), math.sqrt(x * x + y * y + z * z)))
        return False

    # =====================================================================
    #  Skill: questions
    # =====================================================================
    def do_question(self, it: Intent):
        t = it.topic
        kb = self.kb
        if t == 'name':
            ans = 'Me llamo ' + self.robot_name + '. Soy un robot de servicio con base móvil y un brazo de seis grados de libertad.'
        elif t == 'capabilities':
            ans = ('Puedo navegar a lugares de la casa, reconocer objetos con mi cámara, mover mi brazo, '
                   'acercar la mano a un objeto y contestar preguntas.')
        elif t == 'places':
            ans = 'Conozco estos lugares: ' + join_es(self.place_name(k) for k in kb['locations']) + '.'
        elif t == 'objects':
            ans = 'Puedo reconocer: ' + join_es(self.obj_name(k) for k in kb['objects']) + '.'
        elif t == 'where_am_i':
            pose = self.get_robot_pose()
            if pose is None:
                ans = 'No conozco mi posición en este momento.'
            else:
                near = min(kb['locations'].items(), key=lambda kv: math.hypot(kv[1]['x'] - pose[0], kv[1]['y'] - pose[1]))
                d = math.hypot(near[1]['x'] - pose[0], near[1]['y'] - pose[1])
                ans = ('Estoy en las coordenadas %.1f, %.1f del mapa, ' % (pose[0], pose[1]) +
                       ('en ' if d < 0.6 else 'cerca de ') + self.place_name(near[0]) + '.')
        elif t == 'where_object':
            loc = kb['objects'][it.obj].get('location')
            n = self.obj_name(it.obj)
            ans = (n[0].upper() + n[1:] + ' suele estar en ' + self.place_name(loc) + '.') if loc else \
                'No sé dónde está ' + n + '.'
        elif t == 'last_seen':
            ans = ('Lo último que vi fue: ' + join_es(self.last_seen) + '.') if self.last_seen else 'Todavía no he visto nada.'
        elif t == 'time':
            now = datetime.now()
            ans = 'Son las %d con %d minutos.' % (now.hour, now.minute)
        elif t == 'date':
            now = datetime.now()
            ans = 'Hoy es %s %d de %s de %d.' % (DAYS[now.weekday()], now.day, MONTHS[now.month - 1], now.year)
        elif t == 'how_are_you':
            ans = 'Muy bien, mis baterías están cargadas y estoy lista para ayudarte.'
        elif t == 'creator':
            ans = 'Me programó ' + kb.get('creator', 'un equipo de estudiantes') + '.'
        elif t == 'arm_info':
            ans = 'Tengo un brazo x arm de seis articulaciones, que controlo con cinemática inversa por Newton Raphson.'
        elif t == 'thanks':
            ans = 'De nada, para eso estoy.'
        elif t == 'greeting':
            ans = 'Hola, ¿en qué te puedo ayudar?'
        else:
            ans = self.llm_answer(it.text)
            if not ans:
                self.say('No sé la respuesta a esa pregunta. Solo puedo responder sobre mí, la casa y lo que veo.')
                return False
        self.say(ans)
        return True

    # =====================================================================
    #  Optional: LLM (Ollama) for open questions and unknown orders
    # =====================================================================
    def ollama(self, messages, json_format=False, timeout=30):
        if not self.get_parameter('use_llm').value or requests is None:
            return None
        body = {'model': self.get_parameter('llm_model').value, 'messages': messages, 'stream': False}
        if json_format:
            body['format'] = 'json'
        try:
            r = requests.post(self.get_parameter('llm_url').value, json=body, timeout=timeout)
            return r.json()['message']['content']
        except Exception as e:
            self.get_logger().warn('Ollama not available: ' + repr(e))
            return None

    def llm_answer(self, question):
        system = ('Eres ' + self.robot_name + ', un robot de servicio en una casa simulada, para la clase de '
                  'Robots Móviles de la Facultad de Ingeniería de la UNAM. Responde en español, en una o dos '
                  'oraciones de máximo 25 palabras, sin emojis ni formato.')
        return self.ollama([{'role': 'system', 'content': system}, {'role': 'user', 'content': question}])

    def llm_interpret(self, text):
        places = list(self.kb['locations'])
        objs = list(self.kb['objects'])
        poses = list(self.kb['arm_poses'])
        system = (
            'Traduce la orden de un usuario para un robot de servicio a JSON con las claves '
            '"accion", "lugar", "objeto", "pose". accion es una de: navegar, reconocer_todo, buscar, '
            'alcanzar, brazo, saludar, pregunta, imposible, desconocido. lugar debe ser uno de ' + str(places) +
            ' o null. objeto debe ser uno de ' + str(objs) + ' o null. pose debe ser una de ' + str(poses) +
            ' o null. Usa "imposible" si el robot (base con ruedas y un brazo) no puede hacerlo. '
            'Usa "desconocido" si no es una orden ni una pregunta.')
        content = self.ollama([{'role': 'system', 'content': system}, {'role': 'user', 'content': text}],
                              json_format=True)
        if not content:
            return None
        try:
            d = json.loads(content)
        except ValueError:
            return None
        self.get_logger().info('LLM interpretation: ' + str(d))
        a = d.get('accion')
        place = d.get('lugar') if d.get('lugar') in places else None
        obj = d.get('objeto') if d.get('objeto') in objs else None
        pose = d.get('pose') if d.get('pose') in poses else None
        if a == 'navegar':
            return Intent('navigate', place=place, text=text) if place else Intent('unknown_place', text=text)
        if a == 'reconocer_todo':
            return Intent('recognize', text=text)
        if a == 'buscar':
            return Intent('find', obj=obj, text=text) if obj else Intent('unknown_object', text=text)
        if a == 'alcanzar':
            return Intent('reach', obj=obj, text=text) if obj else Intent('unknown_object', text=text)
        if a == 'brazo' and pose:
            return Intent('arm', pose=pose, text=text)
        if a == 'saludar':
            return Intent('wave', text=text)
        if a == 'pregunta':
            return Intent('question', topic='open', text=text)
        if a == 'imposible':
            reason = self.ollama([{'role': 'system', 'content':
                                   'Eres un robot con base de ruedas y un brazo. Explica en una oración '
                                   'corta, en español y en primera persona, por qué no puedes hacer lo que '
                                   'te piden.'}, {'role': 'user', 'content': text}])
            return Intent('impossible', text=text, reply=reason or 'Lo siento, no puedo hacer eso.')
        return None


def main(args=None):
    rclpy.init(args=args)
    node = VoiceCommanderNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
