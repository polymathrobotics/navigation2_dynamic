import pytest
import launch
import launch_testing
import launch_testing.actions
import launch_testing.util
import uuid
import math
from unique_identifier_msgs.msg import UUID
from kf_hungarian_tracker.obstacle_class import ObstacleClass
from launch.actions import IncludeLaunchDescription
from geometry_msgs.msg import Point, Vector3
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

    def setupObstacle(self, x, y, z, vx, vy, vz, uuid):
        obstacle = Obstacle()
        obstacle.uuid = uuid
        obstacle.position.x = x
        obstacle.position.y = y
        obstacle.position.z = z

        obstacle.velocity.x = vx
        obstacle.velocity.y = vy
        obstacle.velocity.z = vz

        obstacle.size.x = 0.0
        obstacle.size.y = 0.0
        obstacle.size.z = 0.0

        obstacle_class = ObstacleClass(
                    obstacle,
                    True,
                    [1e-6, 1e-6, 1e-6],
                    [1.0, 1.0, 1.0, 10.0, 10.0, 10.0],
                    [1e-6, 1e-6, 1e-6],
                )

        return obstacle_class


    def setUp(self):
        # Create a ROS node for tests
        self.received_messages = []
        self.node = rclpy.create_node('listener_node')
        self.publisher_ = self.node.create_publisher(ObstacleArray, '/detection', 10)
        self.odom_publisher_ = self.node.create_publisher(Odometry, '/odom', 10)
        self.timer_period = 0.1  # seconds
        self.timer = self.node.create_timer(self.timer_period, self.timer_callback)
        uuid_msg = UUID()
        uuid_msg.uuid = list(uuid.uuid4().bytes)

        self.obstacle = self.setupObstacle(10.0, 0.0, 0.0, 1.5, 0.0, 0.0, uuid_msg)

        self.tracking_velocity = Vector3()
        self.tracking_velocity.x = 0.0
        self.tracking_velocity.y = 0.0
        self.tracking_velocity.z = 0.0

        self.tracking_point = Point()
        self.tracking_point.x = 0.0
        self.tracking_point.y = 0.0
        self.tracking_point.z = 0.0

        self.velocity_tracking_threshold = 1e-3
        self.position_tracking_threshold = self.obstacle.msg.velocity.x * self.timer_period * 1.1
        self.received_obstacle_array = ObstacleArray()
        self.tracking_sent = False

    def tearDown(self):
        self.node.destroy_node()

    def predict(self, obstacle, dt):
        obstacle.predict(dt)
        obstacle.msg.position.x = float(obstacle.kalman.statePre[0][0])
        obstacle.msg.position.y = float(obstacle.kalman.statePre[1][0])
        obstacle.msg.position.z = float(obstacle.kalman.statePre[2][0])
        obstacle.msg.velocity.x = float(obstacle.kalman.statePre[3][0])
        obstacle.msg.velocity.y = float(obstacle.kalman.statePre[4][0])
        obstacle.msg.velocity.z = float(obstacle.kalman.statePre[5][0])


    def timer_callback(self):

        obstacle_array = ObstacleArray()
        obstacle_array.header.stamp = self.node.get_clock().now().to_msg()
        obstacle_array.header.frame_id = 'front_radar_link'
        self.predict(self.obstacle, self.timer_period)

        obstacle_array.obstacles.append(self.obstacle.msg)

        self.publisher_.publish(obstacle_array)

        odom = Odometry()
        odom.header.stamp = self.node.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = 2.0
        odom.twist.twist.angular.z = 0.0
        self.odom_publisher_.publish(odom)

    def listener_callback(self, msg):
        self.tracking_set = True
        self.received_obstacle_array = msg
        self.tracking_position = msg.obstacles[0].position
        self.tracking_velocity = msg.obstacles[0].velocity
        self.received_messages.append(msg)
    
    def test_message_size(self, device_under_test, proc_output):
        sub = self.node.create_subscription(ObstacleArray, '/tracking', self.listener_callback, 10)
        try:
            end_time = time.time() + 10
            while time.time() < end_time:
                if(self.tracking_sent):
                    self.assertEqual(len(self.received_obstacle_array.obstacles), 1)
        finally:
            self.node.destroy_subscription(sub)


    def test_velocity_compensation(self, device_under_test, proc_output):
        sub = self.node.create_subscription(ObstacleArray, '/tracking', self.listener_callback, 10)
        try:
            transient_time = time.time() + 10
            end_time = time.time() + 40
            while time.time() < end_time:
                rclpy.spin_once(self.node, timeout_sec=0.1)
                
                #Wait for convergence
                if time.time() > transient_time:
                    #check if received obstacle and output tracking has deviated at all
                    ep_x = math.fabs(self.tracking_position.x - self.obstacle.msg.position.x)
                    self.assertLess(ep_x, self.position_tracking_threshold)
                    ep_y = math.fabs(self.tracking_position.y - self.obstacle.msg.position.y)
                    self.assertLess(ep_y, self.position_tracking_threshold)
                    ep_z = math.fabs(self.tracking_position.z - self.obstacle.msg.position.z)
                    self.assertLess(ep_z, self.position_tracking_threshold)

                    ev_x = math.fabs(self.tracking_velocity.x - self.obstacle.msg.velocity.x)
                    self.assertLess(ev_x, self.velocity_tracking_threshold)
                    ev_y = math.fabs(self.tracking_velocity.y - self.obstacle.msg.velocity.y)
                    self.assertLess(ev_y, self.velocity_tracking_threshold)
                    ev_z = math.fabs(self.tracking_velocity.z - self.obstacle.msg.velocity.z)
                    self.assertLess(ev_z, self.velocity_tracking_threshold)

        finally:
            self.node.destroy_subscription(sub)

