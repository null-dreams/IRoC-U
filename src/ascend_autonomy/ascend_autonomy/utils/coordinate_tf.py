import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation as R
import numpy as np

class VIOBridge(Node):
    def __init__(self):
        super().__init__('vio_bridge_node')
        self.camera_to_drone_matrix = np.array([
            [0, 1, 0],
            [1, 0, 0],
            [0, 0, -1]
        ])

        # TODO:
        # Subs: odometry data
        # Pubs: vision pose
        # Cb: vio cb

        # SUBSCRIPTIONS
        # Odometry
        self.vio_sub = self.create_subscription(
            Odometry,
            '/vins_estimator/odometry',
            self.vio_cb,
            10
        )
        
        # PUBLISHERS
        self.vision_pub = self.create_publisher(
            PoseStamped,
            '/mavros/vision_pose/pose',
            10
        )

        self.get_logger().info("VIO Bridge Started.")

    def vio_cb(self, msg):
        pos = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.postion.z
        ])

        quat = [msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w]
        
        pos_transformed = self.camera_to_drone_matrix @ pos
        r_vins = R.from_quat(quat)
        mat_vins = r_vins.as_matrix()

        mat_transformed = self.camera_to_drone_matrix @ mat_vins @ self.camera_to_drone_matrix.T
        quat_transformed = R.from_matrix(mat_transformed).as_quat()

        out_msg = PoseStamped()
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.header.frame_id = "map"

        out_msg.pose.position.x = pos_transformed[0]
        out_msg.pose.position.y = pos_transformed[1]
        out_msg.pose.position.z = pos_transformed[2]

        out_msg.pose.orientation.x = quat_transformed[0]
        out_msg.pose.orientation.y = quat_transformed[1]
        out_msg.pose.orientation.z = quat_transformed[2]
        out_msg.pose.orientation.w = quat_transformed[3]

        self.vision_pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = VIOBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


