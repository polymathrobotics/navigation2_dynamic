import pytest
import launch
import launch_testing
import launch_testing.actions
import launch_testing.util
import uuid
from unique_identifier_msgs.msg import UUID
from kf_hungarian_tracker.obstacle_class import ObstacleClass
from launch.actions import IncludeLaunchDescription

from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import unittest

import rclpy
import time

from nav2_dynamic_msgs.msg import Obstacle, ObstacleArray
from nav_msgs.msg import Odometry

@pytest.mark.launch_test
def generate_test_description():
    device_under_test = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("kf_hungarian_tracker"),
                 "launch/gazebo.launch.py"]
            )
        )
    )
    context = {'device_under_test': device_under_test}
    return (launch.LaunchDescription([device_under_test, launch_testing.actions.ReadyToTest()]),  context)

class TestProcessOutput(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Initialize the ROS context for the test node
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        # Shutdown the ROS context
        rclpy.shutdown()

    def setUp(self):
        # Create a ROS node for tests
        self.received_messages = []
        self.node = rclpy.create_node('listener_node')
        self.publisher_ = self.node.create_publisher(ObstacleArray, '/detection', 10)
        self.odom_publisher_ = self.node.create_publisher(Odometry, '/odom', 10)
        self.timer_period = 0.5  # seconds
        self.timer = self.node.create_timer(self.timer_period, self.timer_callback)
        self.uuid_msg = UUID()
        self.uuid_msg.uuid = list(uuid.uuid4().bytes)

        obstacle = Obstacle()
        obstacle.uuid = self.uuid_msg
        obstacle.position.x = 10.0
        obstacle.position.y = 0.0
        obstacle.position.z = 0.0

        obstacle.velocity.x = -2.0
        obstacle.velocity.y = 0.0
        obstacle.velocity.z = 0.0

        obstacle.size.x = 0.0
        obstacle.size.y = 0.0
        obstacle.size.z = 0.0

        self.obstacle = ObstacleClass(
                    obstacle,
                    True,
                    [1.0, 1.0, 1.0],
                    [1.0, 1.0, 1.0, 10.0, 10.0, 10.0],
                    [2.0, 2.0, 0.5],
                )

    def tearDown(self):
        self.node.destroy_node()

    def timer_callback(self):

        obstacle_array = ObstacleArray()
        obstacle_array.header.stamp = self.node.get_clock().now().to_msg()
        obstacle_array.header.frame_id = 'front_radar_link'
        self.obstacle.predict(self.timer_period)
        obstacle = self.obstacle.msg
        
       # obstacle = Obstacle()
       # obstacle.uuid = self.uuid_msg
       # obstacle.position.x = 10.0
       # obstacle.position.y = 0.0
       # obstacle.position.z = 0.0

       # obstacle.velocity.x = 0.0
       # obstacle.velocity.y = 0.0
       # obstacle.velocity.z = 0.0

       # obstacle.size.x = 0.0
       # obstacle.size.y = 0.0
       # obstacle.size.z = 0.0

        obstacle_array.obstacles.append(obstacle)

        self.publisher_.publish(obstacle_array)

        odom = Odometry()
        odom.header.stamp = self.node.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = 2.0
        odom.twist.twist.angular.z = 0.0
        self.odom_publisher_.publish(odom)

    def listener_callback(self, msg):
        self.received_messages.append(msg)

    def test_velocity_compensation(self, device_under_test, proc_output):
        sub = self.node.create_subscription(ObstacleArray, '/tracking', self.listener_callback, 10)
        try:
            end_time = time.time() + 30
            while time.time() < end_time:
                rclpy.spin_once(self.node, timeout_sec=0.1)

            self.assertGreater(len(self.received_messages), 10)
        finally:
            self.node.destroy_subscription(sub)
