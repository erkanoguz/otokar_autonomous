#!/usr/bin/env python3
"""Turns Advanced Navigation fix + orientation into topics Mapviz can draw.

Subscribes:
  /local_xy_origin            geometry_msgs/PoseStamped (swri initialize_origin)
  ~fix   (/adnav_node/nav_sat_fix)   sensor_msgs/NavSatFix
  ~imu   (/adnav_node/imu)           sensor_msgs/Imu, orientation in ENU (REP 103)
  ~twist (/adnav_node/twist)         geometry_msgs/Twist, straight from the
                 system state packet: linear = NED velocity (world frame),
                 angular = body rates in FRD (x fwd, y right, z down)
  ~filter_status (/adnav_node/filter_status) diagnostic_msgs/DiagnosticStatus

Publishes:
  ~odom          (/adnav_node/heading_odom) nav_msgs/Odometry in the local_xy
                 frame, position from the fix, orientation from the IMU,
                 twist in child_frame_id (base_link, FLU) as REP 105 requires.
                 Draw it with the Mapviz odometry plugin (arrows).
  ~heading_text  (/adnav_node/heading_text) std_msgs/String, e.g.
                 "Heading 123.4° (dual antenna)". Mapviz string plugin.

Heading is shown as a compass heading: degrees clockwise from true north.
"""
import math

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from swri_transform_util.wgs84_transformer import Wgs84Transformer, yaw_from_quaternion


class AdnavHeadingViz(Node):

    def __init__(self):
        super().__init__('adnav_heading_viz')
        self.declare_parameter('local_xy_frame', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.frame = self.get_parameter('local_xy_frame').value
        self.child_frame = self.get_parameter('child_frame_id').value

        self.transformer = None
        self.origin_yaw = 0.0
        self.imu = None
        self.twist = None
        self.dual_antenna = None

        origin_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, '/local_xy_origin', self.on_origin, origin_qos)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, 10)
        self.create_subscription(Twist, 'twist', self.on_twist, 10)
        self.create_subscription(DiagnosticStatus, 'filter_status', self.on_filter_status, 10)

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.text_pub = self.create_publisher(String, 'heading_text', 10)
        self.create_timer(0.2, self.publish_text)

    def on_origin(self, msg):
        self.transformer = Wgs84Transformer(msg)
        self.origin_yaw = yaw_from_quaternion((
            msg.pose.orientation.x, msg.pose.orientation.y,
            msg.pose.orientation.z, msg.pose.orientation.w))
        self.get_logger().info(
            'Local origin: lat %.7f lon %.7f' % (msg.pose.position.y, msg.pose.position.x))

    def on_imu(self, msg):
        self.imu = msg

    def on_twist(self, msg):
        self.twist = msg

    def on_filter_status(self, msg):
        self.dual_antenna = 'Dual Antenna Heading Active' in msg.message

    def enu_yaw(self):
        q = self.imu.orientation
        return yaw_from_quaternion((q.x, q.y, q.z, q.w))

    def on_fix(self, fix):
        if self.transformer is None or self.imu is None:
            return
        if fix.status.status < NavSatFix().status.STATUS_FIX:
            return
        if not (math.isfinite(fix.latitude) and math.isfinite(fix.longitude)):
            return

        x, y = self.transformer.wgs84_to_local_xy([[fix.latitude, fix.longitude]])[0]
        # Yaw in the local_xy frame (differs from ENU only if the origin has a heading).
        yaw = self.enu_yaw() - self.origin_yaw

        odom = Odometry()
        odom.header.stamp = fix.header.stamp
        odom.header.frame_id = self.frame
        odom.child_frame_id = self.child_frame
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        if self.twist is not None:
            self.fill_body_twist(odom, self.enu_yaw())
        self.odom_pub.publish(odom)

    def fill_body_twist(self, odom, enu_yaw):
        """NED world velocity + FRD body rates -> FLU body twist.

        Yaw-only rotation (2D): fine for a ground vehicle, small error on slopes.
        The twist message has no stamp; at 50 Hz it may lag the fix by one
        packet (20 ms), which does not matter for display.
        """
        v_n = self.twist.linear.x
        v_e = self.twist.linear.y
        v_d = self.twist.linear.z
        c, s = math.cos(enu_yaw), math.sin(enu_yaw)
        # ENU (east, north) -> body (forward, left)
        odom.twist.twist.linear.x = c * v_e + s * v_n
        odom.twist.twist.linear.y = -s * v_e + c * v_n
        odom.twist.twist.linear.z = -v_d
        # FRD -> FLU
        odom.twist.twist.angular.x = self.twist.angular.x
        odom.twist.twist.angular.y = -self.twist.angular.y
        odom.twist.twist.angular.z = -self.twist.angular.z

    def publish_text(self):
        if self.imu is None:
            return
        heading = (90.0 - math.degrees(self.enu_yaw())) % 360.0
        if self.dual_antenna is None:
            source = ''
        elif self.dual_antenna:
            source = ' (dual antenna)'
        else:
            source = ' (dual antenna NOT active)'
        self.text_pub.publish(String(data='Heading %.1f°%s' % (heading, source)))


def main():
    rclpy.init()
    node = AdnavHeadingViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
