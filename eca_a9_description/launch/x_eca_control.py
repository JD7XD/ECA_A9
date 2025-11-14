from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
import rclpy
from rclpy.node import Node as RclpyNode
from uuv_gazebo_ros_plugins_msgs.msg import FloatStamped
import threading
import subprocess
import os

class DepthMonitor(RclpyNode):
    def __init__(self):
        super().__init__('depth_monitor')
        self.subscription = self.create_subscription(FloatStamped, '/eca_a9/depth_reached', self.callback, 10)
    def callback(self, msg):
        if msg.data == 1:
            subprocess.call(['pkill', '-f', 'pitch_ditch'])
            os._exit(0)

def monitor_thread():
    rclpy.init()
    node = DepthMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

def launch_setup(context, *args, **kwargs):
    t = threading.Thread(target=monitor_thread, daemon=True)
    t.start()
    pitch_ditch_node = Node(package='eca_a9_description', executable='pitch_ditch', name='pitch_ditch')
    return [pitch_ditch_node]

def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
