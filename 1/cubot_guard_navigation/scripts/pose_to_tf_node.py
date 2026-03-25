#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import tf_transformations
import numpy as np

class PoseToTfNode(Node):
    def __init__(self):
        super().__init__('pose_to_tf_node')
        self.declare_parameter('pose_topic', '/posestamped')
        # 【极度关键】：必须监听原始倒置的 /Odometry，因为 KISS-ICP 监听的也是倒置的原始雷达
        self.declare_parameter('odom_topic', '/Odometry')  
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        
        self.pose_topic = self.get_parameter('pose_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value

        self.tf_broadcaster = TransformBroadcaster(self)
        self.latest_pose = None
        self.latest_odom = None
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE

        self.pose_sub = self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, qos)
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, qos)

    def pose_callback(self, msg: PoseStamped):
        self.latest_pose = msg
        self.compute_and_publish_tf()

    def odom_callback(self, msg: Odometry):
        self.latest_odom = msg
        self.compute_and_publish_tf()

    def compute_and_publish_tf(self):
        if self.latest_pose is None or self.latest_odom is None:
            return
        try:
            T_map_body = self.pose_to_matrix(self.latest_pose.pose)
            T_odom_body = self.pose_to_matrix(self.latest_odom.pose.pose)

            # 负负得正：倒置的全局位姿 减去 倒置的局部里程计 = 绝对水平的 map->odom
            T_map_odom = T_map_body @ np.linalg.inv(T_odom_body)

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.map_frame
            t.child_frame_id = self.odom_frame
            
            t.transform.translation.x = T_map_odom[0, 3]
            t.transform.translation.y = T_map_odom[1, 3]
            t.transform.translation.z = T_map_odom[2, 3]

            quat = tf_transformations.quaternion_from_matrix(T_map_odom)
            t.transform.rotation.x = quat[0]
            t.transform.rotation.y = quat[1]
            t.transform.rotation.z = quat[2]
            t.transform.rotation.w = quat[3]
            
            self.tf_broadcaster.sendTransform(t)
        except Exception as e:
            pass

    def pose_to_matrix(self, pose) -> np.ndarray:
        q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        T = tf_transformations.quaternion_matrix(q)
        T[0, 3] = pose.position.x
        T[1, 3] = pose.position.y
        T[2, 3] = pose.position.z
        return T

def main(args=None):
    rclpy.init(args=args)
    node = PoseToTfNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
