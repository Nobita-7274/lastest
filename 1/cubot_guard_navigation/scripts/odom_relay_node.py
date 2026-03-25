#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import tf_transformations
import math

class OdomRelayNode(Node):
    def __init__(self):
        super().__init__('odom_relay')
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE

        self.pub = self.create_publisher(Odometry, '/odom', qos)
        self.sub = self.create_subscription(Odometry, '/Odometry', self.callback, qos)
        self.tf_broadcaster = TransformBroadcaster(self)

    def callback(self, msg: Odometry):
        # 1. T_odom_body: 提取 FAST-LIO 原始倒置位姿
        q_orig = [
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        ]
        T_odom_body = tf_transformations.quaternion_matrix(q_orig)
        T_odom_body[0, 3] = msg.pose.pose.position.x
        T_odom_body[1, 3] = msg.pose.pose.position.y
        T_odom_body[2, 3] = msg.pose.pose.position.z

        # 2. T_body_base: 定义传感器到底盘的变换 (传感器相对于底盘是倒置的，Roll=180度)
        q_body_base = tf_transformations.quaternion_from_euler(math.pi, 0, 0)
        T_body_base = tf_transformations.quaternion_matrix(q_body_base)

        # 3. T_odom_base: 矩阵相乘，完美解算出底盘在世界中的正向位姿
        T_odom_base = T_odom_body @ T_body_base

        # 4. 构造正向的 Odometry 和 TF
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        
        msg.pose.pose.position.x = T_odom_base[0, 3]
        msg.pose.pose.position.y = T_odom_base[1, 3]
        msg.pose.pose.position.z = T_odom_base[2, 3]
        
        q_new = tf_transformations.quaternion_from_matrix(T_odom_base)
        msg.pose.pose.orientation.x = q_new[0]
        msg.pose.pose.orientation.y = q_new[1]
        msg.pose.pose.orientation.z = q_new[2]
        msg.pose.pose.orientation.w = q_new[3]

        # 5. 同步修正物理速度 (倒置时，Y 轴和 Z 轴线速度、角速度反转)
        msg.twist.twist.linear.y *= -1.0
        msg.twist.twist.linear.z *= -1.0
        msg.twist.twist.angular.y *= -1.0
        msg.twist.twist.angular.z *= -1.0

        self.pub.publish(msg)

        # 广播回正的 TF
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = T_odom_base[0, 3]
        t.transform.translation.y = T_odom_base[1, 3]
        t.transform.translation.z = T_odom_base[2, 3]
        t.transform.rotation.x = q_new[0]
        t.transform.rotation.y = q_new[1]
        t.transform.rotation.z = q_new[2]
        t.transform.rotation.w = q_new[3]

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = OdomRelayNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
