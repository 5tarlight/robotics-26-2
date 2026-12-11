"""ROS 2 boundary for Duckiebot. Import after starting the Isaac Sim ROS bridge."""

import math
import time
from array import array

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterType, SetParametersResult
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64MultiArray

from scene import LED_COLORS


class DuckiebotNode(Node):
    def __init__(self, manual, set_led, twist_to_wheels, *, integrated_handoff=False):
        super().__init__("duckiebot_sim")
        self.manual = manual
        self.set_led = set_led
        self.twist_to_wheels = twist_to_wheels
        self.command = (0.0, 0.0)
        self.command_time = float("-inf")
        self.arrived = False
        self.loaded = False
        self.camera_pub = self.create_publisher(Image, "/duckie/camera/image_raw", qos_profile_sensor_data)
        self.arrival_pub = self.create_publisher(
            Bool, "/mission/arrived", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.loaded_pub = self.create_publisher(Bool, "/mission/loaded", 10) if integrated_handoff else None
        self.create_subscription(Twist, "/duckie/cmd_vel", self._on_twist, 1)
        self.create_subscription(Float64MultiArray, "/duckie/wheel_cmd", self._on_wheels, 1)
        self.create_subscription(Bool, "/mission/loaded", self._on_loaded, 10)
        self.create_service(SetParametersAtomically, "/duckie_led_control", self._on_led)

    def _on_twist(self, message):
        v, omega = message.linear.x, message.angular.z
        if math.isfinite(v) and math.isfinite(omega):
            self._store_command(self.twist_to_wheels(v, omega))

    def _on_wheels(self, message):
        if len(message.data) == 2 and all(map(math.isfinite, message.data)):
            self._store_command(message.data)

    def _store_command(self, wheels):
        self.command = tuple(max(-14.0, min(14.0, value)) for value in wheels)
        self.command_time = time.monotonic()

    def wheel_command(self):
        return self.command if time.monotonic() - self.command_time <= 0.6 else (0.0, 0.0)

    def _on_led(self, request, response):
        params = request.parameters
        if len(params) == 1 and params[0].name == "color" and params[0].value.type == ParameterType.PARAMETER_STRING:
            color = params[0].value.string_value
            if color in LED_COLORS and (self.manual or color != "blue" or self.loaded):
                self.set_led(color)
                response.result = SetParametersResult(successful=True)
                return response
        response.result = SetParametersResult(
            successful=False, reason="Use color=red, green or blue. Automatic blue requires mission/loaded."
        )
        return response

    def _on_loaded(self, message):
        if message.data and self.arrived and not self.loaded:
            self.loaded = True
            self.set_led("blue")

    def publish_camera(self, frame):
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "duckie_front_camera_optical_frame"
        message.height, message.width = frame.shape[:2]
        message.encoding = "rgb8"
        message.step = message.width * 3
        message.data = array("B", frame.tobytes())
        self.camera_pub.publish(message)

    def publish_arrival(self):
        if not self.arrived:
            self.arrival_pub.publish(Bool(data=True))
            self.arrived = True

    def publish_loaded(self):
        message = Bool(data=True)
        self.loaded_pub.publish(message)
        self._on_loaded(message)
