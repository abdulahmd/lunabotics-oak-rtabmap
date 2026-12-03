#!/usr/bin/env python3

import sys
import math
import rclpy

# ROS2 Python imports
from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy

from apriltag_msgs.msg import AprilTagDetectionArray
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log
from tf2_ros import Buffer, TransformListener, TransformException

"""
map:	    A reference coordinate system for the environment
base_link:	A reference coordinate system attached to the rover's body
oak:	    A coordinate system attached to OAK-D camera
tag36h11:6:	A coordinate system attached to AprilTag 6

Foxglove (foxglove_bridge, port 8765):
/tag_nav/log    Navigation log only. Add a Log panel and set its topic to /tag_nav/log
/tag_nav/goal   Current nav goal (PoseStamped). Turn it on in the 3D panel
"""

GOAL_STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


# Create a ROS2 node that navigates to AprilTags when detected.
# target_id=None: go to every tag it sees (each one once). target_id=N: only go to tag N.
class TagNavigator(Node):
    def __init__(self, target_id=None):
        super().__init__('tag_navigator')

        # Initialize the target AprilTag ID and related parameters
        self.target_id = target_id
        self.stop_distance = 0.8                        # meters away from the tag
        self.retry_delay = 10.0                         # seconds before retrying a tag whose navigation failed
        self.busy = False                               # Flag to indicate if the node is currently navigating
        self.finished = False                           # Flag to indicate if the navigation is complete
        self.current_tag = None                         # Tag ID currently being navigated to
        self.visited = set()                            # Tags already reached (not navigated to again)
        self.failed_at = {}                             # tag ID -> time its navigation last failed
        self.tf_missing = {}                            # tag ID -> time its TF was first found missing
        self.tf_grace = 1.0                             # seconds a tag's TF may lag its detection before warning

        # Set up the TF2 buffer and listener to get transforms
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # Create an action client for navigation
        self.nav_client = ActionClient(                 # create a ROS2 action client
            self, NavigateToPose, '/navigate_to_pose'   # action name
        )

        # Subscribe to AprilTag detections (mapping.sh remaps apriltag_node's output to this topic)
        self.subscription = self.create_subscription(   # create a ROS2 subscriber
            AprilTagDetectionArray,                     # message type we want to receive
            '/apriltag/detections',                     # topic name
            self.detection_callback,                    # function to call when msg is received
            10                                          # depth of the msg queue
        )

        # Foxglove outputs. Transient local: Foxglove gets the last messages even if it connects late.
        latched = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.log_pub = self.create_publisher(Log, '/tag_nav/log', latched)
        self.goal_pub = self.create_publisher(PoseStamped, '/tag_nav/goal', latched)

        # Apriltag scanning message
        if target_id is None:
            self.log(Log.INFO, 'Scanning for AprilTags (any ID)...')
        else:
            self.log(Log.INFO, f'Scanning for AprilTag {target_id}...')

    # Log to the terminal + /rosout AND to /tag_nav/log (its own Foxglove Log panel)
    def log(self, level, text):
        if level == Log.ERROR:
            self.get_logger().error(text)
        elif level == Log.WARN:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        msg = Log()
        msg.stamp = self.get_clock().now().to_msg()
        msg.level = level[0] if isinstance(level, bytes) else level  # Log.INFO etc. are bytes in Python
        msg.name = self.get_name()
        msg.msg = text
        msg.file, msg.function, msg.line = __file__, 'tag_navigator', 0
        self.log_pub.publish(msg)

    # Same, but at most once per `period` seconds per message key (detections arrive at 30 Hz)
    def log_throttled(self, level, key, text, period=5.0):
        now = self.get_clock().now().nanoseconds / 1e9
        if not hasattr(self, '_last_log'):
            self._last_log = {}
        if now - self._last_log.get(key, -1e9) >= period:
            self._last_log[key] = now
            self.log(level, text)

    # Callback function for AprilTag detections (callback function gets executed automatically when an event occurs)
    def detection_callback(self, msg):
        if self.busy or self.finished:
            return

        ids = [d.id for d in msg.detections]            # Get a list of detected AprilTag IDs from msg
        if self.target_id is not None:
            ids = [i for i in ids if i == self.target_id]

        now = self.get_clock().now().nanoseconds / 1e9
        for tag_id in ids:
            if tag_id in self.visited:
                self.log_throttled(Log.INFO, f'seen{tag_id}',
                                   f'Tag {tag_id} already visited, skipping', period=10.0)
                continue
            if now - self.failed_at.get(tag_id, -1e9) < self.retry_delay:
                continue
            self.log_throttled(Log.INFO, f'found{tag_id}', f'Found AprilTag {tag_id}!')  # AprilTag found
            if self.navigate(tag_id):                   # Call nav funct. to move to da AprilTag
                return

    # Navigate to the AprilTag using the Nav2 action server
    #                                                    ------------
    #                     -----------                    | AprilTag |
    #                     |         |                    -----------
    #                     |  Rover  |
    #                     |         |
    #                     -----------
    # Returns True if a goal was sent (or the tag needed no goal).
    def navigate(self, tag_id):
        tag_frame = f'tag36h11:{tag_id}'                    # TF frame name for the AprilTag
        try:
            # Position of AprilTag relative to
            # map frame (global coordinate frame)
            tag_tf = self.tf_buffer.lookup_transform(       # Time() requests the latest transform from the TF2 buffer
                'map', tag_frame, Time()                    # map--target coordinate frame,
            )                                               # tag_frame--source coordinate frame

            # Position of rover relative to map frame
            robot_tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time()
            )

        # Print warning if TF2 fails to retrieve transform and position info
        except TransformException as exc:
            # A tag's first detection can arrive just before apriltag_node's TF for it does
            # (the next detection then works): only warn if it's still missing a second later.
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.tf_missing.setdefault(tag_id, now) > self.tf_grace:
                self.log_throttled(Log.WARN, 'tf', f'Waiting for TF: {exc}')
            return False
        self.tf_missing.pop(tag_id, None)

        # Prevent navigation towards old AprilTag positions
        tag_stamp = Time.from_msg(tag_tf.header.stamp)      # convert ROS timestamp into Python ROS2 Time obj and store in tag_stamp
        age = (
            self.get_clock().now() - tag_stamp              # compute age of 4Tag detection
        ).nanoseconds / 1e9

        if age < 0 or age > 1.0:                            # age is neg indicatesrecordings from the future
            self.log_throttled(Log.WARN, 'stale',           # age > 1.0 sec indicates that the transform is too old
                               f'Tag {tag_id} transform is stale ({age:.1f} s old)')
            return False

        """

        𝓒𝓪𝓵𝓬𝓾𝓵𝓪𝓽𝓮 𝓭𝓲𝓼𝓽𝓪𝓷𝓬𝓮 𝓫𝓮𝓽𝔀𝓮𝓮𝓷 𝓻𝓸𝓿𝓮𝓻 𝓪𝓷𝓭 𝓐𝓹𝓻𝓲𝓵𝓣𝓪𝓰 𝓾𝓼𝓲𝓷𝓰 𝓽𝓱𝓮𝓲𝓻 𝓻𝓮𝓵𝓪𝓽𝓲𝓿𝓮 𝓹𝓸𝓼 𝓽𝓸 𝓽𝓱𝓮 𝓶𝓪𝓹 𝓯𝓻𝓪𝓶𝓮

        """
        tx = tag_tf.transform.translation.x                 # 4Tag x_pos relative to map frame
        ty = tag_tf.transform.translation.y                 # 4Tag y_pos relative to map frame

        rx = robot_tf.transform.translation.x               # rover x_pos relative to map frame
        ry = robot_tf.transform.translation.y               # rover y_pos relative to map frame


        dx = tx - rx                                        # distance between rover and 4Tag in x direction
        dy = ty - ry                                        # distance between rover and 4Tag in y direction

        # Compute Euclidean distance between rover and AprilTag
        distance = math.hypot(dx, dy)

        # Stops the rover if it is already within the stopping distance
        if distance <= self.stop_distance:
            self.log(Log.INFO, f'Tag {tag_id}: already within stopping distance ({distance:.2f} m)')
            self.tag_done(tag_id)
            return True

        # Approach the AprilTag but stop at a specified distance away from it
        gx = tx - self.stop_distance * dx / distance        # x_pos of goal relative to map frame
        gy = ty - self.stop_distance * dy / distance        # y_pos of goal relative ot map frame

        # Compute the angle of the displacement vector from the rover and AprilTag
        # with respoect to the positive x-axis
        yaw = math.atan2(dy, dx)

        """
        pose: PoseStamped Object containing:
        + header: coordinate frame and timestamp
        + pose: position and orientation
        """
        # Create a navigation goal object
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'

        # retrieve the current time and convert it to a ROS2 timestamp message
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        # Set the goal position and orientation based on the computed values
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        # Print warning if Nav2 is not ready to receive goals
        if not self.nav_client.server_is_ready():
            self.log_throttled(Log.WARN, 'nav2', 'Nav2 is not ready')
            return False

        # Set the busy flag to True to indicate that the node is currently navigating
        self.busy = True
        self.current_tag = tag_id

        # Log the goal pos and show it in Foxglove's 3D panel
        self.log(Log.INFO,
                 f'Tag {tag_id} at map ({tx:.2f}, {ty:.2f}), {distance:.2f} m away. '
                 f'Goal: x={gx:.2f}, y={gy:.2f}, yaw={math.degrees(yaw):.0f} deg')
        self.goal_pub.publish(goal.pose)

        # Send goal to Nav2
        future = self.nav_client.send_goal_async(goal)
        # When this Future finishes, automatically execute my goal_response() function.
        future.add_done_callback(self.goal_response)
        return True


    def goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.log(Log.ERROR, f'Tag {self.current_tag}: {exc}')
            self.tag_failed()
            return

        # Nav2 rejected goal
        if not handle.accepted:
            self.log(Log.ERROR, f'Tag {self.current_tag}: Nav2 rejected goal')
            self.tag_failed()
            return

        self.log(Log.INFO, f'Tag {self.current_tag}: Nav2 accepted goal')

        """

        'future': object representing the result of an asynchronous operation that may finish later

        """
        future = handle.get_result_async()
        future.add_done_callback(self.goal_result)

    def goal_result(self, future):
        try:
            status = future.result().status

            # Successfully reached the goal
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.log(Log.INFO, f'Tag {self.current_tag} reached!')
                self.tag_done(self.current_tag)
                return
            self.log(Log.WARN, f'Tag {self.current_tag}: navigation ended with status '
                               f'{GOAL_STATUS_NAMES.get(status, status)}')

        except Exception as exc:
            self.log(Log.ERROR, f'Tag {self.current_tag}: {exc}')

        self.tag_failed()

    # Tag reached: never navigate to it again; single-target mode exits
    def tag_done(self, tag_id):
        self.visited.add(tag_id)
        self.busy = False
        self.current_tag = None
        self.log(Log.INFO, f'Tag {tag_id} visited. Visited tags: {sorted(self.visited)}')
        if self.target_id is not None:
            self.log(Log.INFO, f'Target tag {tag_id} visited. Tag navigation done.')
            self.finished = True
        else:
            self.log(Log.INFO, 'Scanning for new tags...')

    # Navigation failed: try this tag again after retry_delay if it's still seen
    def tag_failed(self):
        self.failed_at[self.current_tag] = self.get_clock().now().nanoseconds / 1e9
        self.log(Log.INFO, f'Will retry tag {self.current_tag} in {self.retry_delay:.0f} s if still seen')
        self.busy = False
        self.current_tag = None


def main():
    # Optional TAG_ID: only navigate to that tag. Without it, navigate to every tag seen.
    if len(sys.argv) > 2:
        print('Usage: python3 TagNavigator.py [TAG_ID]')
        return

    # Validate that the provided TAG_ID is an integer
    tag_id = None
    if len(sys.argv) == 2:
        try:
            tag_id = int(sys.argv[1])
        except ValueError:
            print('TAG_ID must be an integer')
            return

    # Initialize the ROS2 Python client library
    rclpy.init()
    node = TagNavigator(tag_id)

    try:
        # Keep spinning after the target tag is done (detections are ignored then), so /tag_nav/log
        # keeps its latched history and a Foxglove that connects later still sees "visited".
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Clean up and shut down the ROS2 node
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
