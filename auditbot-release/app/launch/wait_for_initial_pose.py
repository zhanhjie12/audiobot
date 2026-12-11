"""Start navigation only after AMCL has a pose from the current scene.

This deliberately does not invent or restore a pose. The operator must set the
current pose in RViz while the robot is stopped; only then are Nav2 nodes activated.
"""
import time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node


class PoseGate(Node):
    def __init__(self):
        super().__init__('auditbot_wait_for_initial_pose')
        self.pose_seen = False
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose, 10)
        self.client = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')

    def pose(self, message):
        if message.header.frame_id == 'map':
            self.pose_seen = True


rclpy.init()
node = PoseGate()
future = None
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.1)
        if not node.pose_seen or not node.client.service_is_ready():
            continue
        if future is None:
            request = ManageLifecycleNodes.Request()
            request.command = ManageLifecycleNodes.Request.STARTUP
            future = node.client.call_async(request)
        if future.done():
            response = future.result()
            if response and response.success:
                node.get_logger().info('AMCL pose received; navigation lifecycle started')
                break
            node.get_logger().warning('Navigation lifecycle start failed; retrying')
            future = None
            time.sleep(1.0)
finally:
    node.destroy_node()
    rclpy.shutdown()
