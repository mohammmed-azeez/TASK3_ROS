import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from builtin_interfaces.msg import Time
import math


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        
        # Action Client for Navigation
        self._action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        
        # Subscriber for Green Object Detection
        self.create_subscription(Point, '/green_object_location', self.green_object_callback, 10)
        
        # Waypoints (x, y) - Placeholder coordinates, should be updated with real map coordinates
        self.waypoints = [
            (1.0, 0.0),
            (2.0, 1.0),
            (0.0, 2.0),
            (-1.0, 1.0)
        ]
        self.current_waypoint_index = 0
        
        # State Machine
        self.PATROL = 0
        self.INVESTIGATING = 1
        self.WAITING = 2
        self.state = self.PATROL
        
        self.green_object_location = None
        self.goal_handle = None
        self.wait_start_time = None
        
        # Wait for action server
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Action server available.')
        
        # Start Patrol
        self.timer = self.create_timer(1.0, self.control_loop)
        self.navigation_active = False

    def control_loop(self):
        if self.state == self.PATROL:
            if not self.navigation_active:
                self.send_waypoint_goal()
                
        elif self.state == self.INVESTIGATING:
            if not self.navigation_active and self.green_object_location:
                self.send_investigation_goal()
                
        elif self.state == self.WAITING:
            if self.wait_start_time is None:
                 self.state = self.PATROL # Should not happen if set correctly
            
            # Check if 3 seconds have passed
            elapsed_time = (self.get_clock().now() - self.wait_start_time).nanoseconds / 1e9
            if elapsed_time > 3.0:
                self.get_logger().info('Wait complete. Resuming patrol.')
                self.state = self.PATROL
                self.green_object_location = None
                self.wait_start_time = None

    def send_waypoint_goal(self):
        waypoint = self.waypoints[self.current_waypoint_index]
        self.get_logger().info(f'Navigating to waypoint {self.current_waypoint_index}: {waypoint}')
        self.send_goal(waypoint[0], waypoint[1])
        self.navigation_active = True

    def send_investigation_goal(self):
        if self.green_object_location:
            self.get_logger().info(f'Investigating green object at {self.green_object_location}')
            self.send_goal(self.green_object_location.x, self.green_object_location.y)
            self.navigation_active = True

    def send_goal(self, x, y):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        
        # Orientation (Identity quaternion for now)
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0
        
        self._send_goal_future = self._action_client.send_goal_async(goal_msg)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            self.navigation_active = False
            return

        self.get_logger().info('Goal accepted')
        self.goal_handle = goal_handle
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status
        self.navigation_active = False
        
        if status == 4: # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
            if self.state == self.PATROL:
                self.current_waypoint_index = (self.current_waypoint_index + 1) % len(self.waypoints)
            elif self.state == self.INVESTIGATING:
                self.get_logger().info('Reached green object. Waiting...')
                self.wait_start_time = self.get_clock().now()
                self.state = self.WAITING
        else:
            self.get_logger().info(f'Navigation failed with status: {status}')
            # Retry or move to next waypoint? For now, just retry next loop or move on
            if self.state == self.PATROL:
                 self.current_waypoint_index = (self.current_waypoint_index + 1) % len(self.waypoints)

    def green_object_callback(self, msg):
        if self.state == self.PATROL:
            self.get_logger().info('Green object detected! Interrupting patrol.')
            self.green_object_location = msg
            
            # Cancel current goal if moving
            if self.navigation_active and self.goal_handle:
                self.get_logger().info('Cancelling current goal...')
                self.goal_handle.cancel_goal_async()
                # For simplicity in this minitask, we might just overwrite the state and let the next loop handle it
                # But correct way is to cancel.
                # However, NavigateToPose is preemptible. Sending a new goal preempts the old one?
                # Actually, usually we should cancel explicitly or just send a new goal if the server supports preemption.
                # Let's switch state and let the control loop handle sending the new goal.
            
            self.state = self.INVESTIGATING
            self.navigation_active = False # Force new goal sending

def main(args=None):
    rclpy.init(args=args)
    navigation_node = NavigationNode()
    rclpy.spin(navigation_node)
    navigation_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
