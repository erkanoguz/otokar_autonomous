import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PointStamped
from geographic_msgs.msg import GeoPose
from nav2_msgs.action import FollowGPSWaypoints
from action_msgs.msg import GoalStatus


class InteractiveGpsWpCommander(Node):

    def __init__(self):
        super().__init__('gps_wp_commander')

        self.goal_active = False

        # Nav2 GPS waypoint action client
        self.action_client = ActionClient(
            self,
            FollowGPSWaypoints,
            '/follow_gps_waypoints'
        )

        # Mapviz clicked point subscriber
        self.subscription = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.mapviz_wp_cb,
            10
        )

        self.get_logger().info(
            'GPS Waypoint Commander started.'
        )

    def mapviz_wp_cb(self, msg):

        if msg.header.frame_id != 'wgs84':
            self.get_logger().error(
                f'Invalid frame: {msg.header.frame_id}'
            )
            return

        if self.goal_active:
            self.get_logger().warn(
                'A waypoint task is already active.'
            )
            return

        if not self.action_client.server_is_ready():
            self.get_logger().warn(
                'GPS waypoint action server is not ready.'
            )
            return

        latitude = msg.point.y
        longitude = msg.point.x

        self.get_logger().info(
            f'GPS goal received: '
            f'Lat={latitude}, Lon={longitude}'
        )

        # Create GPS waypoint
        waypoint = GeoPose()

        waypoint.position.latitude = latitude
        waypoint.position.longitude = longitude
        waypoint.position.altitude = 0.0

        # Default orientation (yaw = 0)
        waypoint.orientation.x = 0.0
        waypoint.orientation.y = 0.0
        waypoint.orientation.z = 0.0
        waypoint.orientation.w = 1.0

        # Create action goal
        goal_msg = FollowGPSWaypoints.Goal()
        goal_msg.gps_poses = [waypoint]

        self.goal_active = True

        # Send goal asynchronously
        send_goal_future = (
            self.action_client.send_goal_async(
                goal_msg,
                feedback_callback=self.feedback_callback
            )
        )

        send_goal_future.add_done_callback(
            self.goal_response_callback
        )

    def goal_response_callback(self, future):

        try:
            goal_handle = future.result()
        except Exception as exc:
            self.goal_active = False
            self.get_logger().error(str(exc))
            return

        if not goal_handle.accepted:
            self.goal_active = False
            self.get_logger().error(
                'GPS waypoint goal rejected.'
            )
            return

        self.get_logger().info(
            'GPS waypoint goal accepted.'
        )

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            self.result_callback
        )

    def feedback_callback(self, feedback_msg):

        current_waypoint = (
            feedback_msg.feedback.current_waypoint
        )

        self.get_logger().info(
            f'Current waypoint: {current_waypoint}',
            throttle_duration_sec=2.0
        )

    def result_callback(self, future):

        self.goal_active = False

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(str(exc))
            return

        status = response.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            if response.result.missed_waypoints:
                self.get_logger().warn(
                    'Task finished with missed waypoints.'
                )
            else:
                self.get_logger().info(
                    'GPS waypoint successfully reached.'
                )

        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error(
                'GPS waypoint task aborted.'
            )

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(
                'GPS waypoint task canceled.'
            )

        else:
            self.get_logger().warn(
                f'Task finished with status: {status}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = InteractiveGpsWpCommander()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()