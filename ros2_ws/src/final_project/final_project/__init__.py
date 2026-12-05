#!/usr/bin/env python3
"""Síntesis de voz: lo que llegue a /hri/tts se dice en voz alta (espeak-ng)."""
import subprocess
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class TTSNode(Node):
    def __init__(self):
        super().__init__('tts_node')
        self.declare_parameter('voice', 'es-419')   # español latino
        self.declare_parameter('speed', 150)
        self.voice = self.get_parameter('voice').value
        self.speed = str(self.get_parameter('speed').value)

        self.q = queue.Queue()
        self.busy_pub = self.create_publisher(Bool, '/hri/tts_busy', 10)
        self.create_subscription(String, '/hri/tts', lambda m: self.q.put(m.data), 10)
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info('TTS listo.')

    def worker(self):
        while rclpy.ok():
            text = self.q.get()
            self.busy_pub.publish(Bool(data=True))
            self.get_logger().info(f'Robot dice: "{text}"')
            try:
                subprocess.run(['espeak-ng', '-v', self.voice, '-s', self.speed, text],
                               check=False)
            except FileNotFoundError:
                self.get_logger().error('Instala espeak-ng: sudo apt install espeak-ng')
            self.busy_pub.publish(Bool(data=False))


def main():
    rclpy.init()
    node = TTSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()