import math
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import String
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


READY_ARM_JOINTS = (
    "joint_lift", "wrist_extension", "joint_wrist_yaw", "joint_wrist_pitch",
    "joint_wrist_roll",
)


class PickupState(Enum):
    IDLE = auto()
    READY = auto()
    HOLDING = auto()
    AT_RECIPIENT = auto()
    COMPLETE = auto()
    HANDOFF_COMPLETE = auto()
    TURN_UNCONFIRMED = auto()


STAGE_ACTIVITY = {
    "READY": ("Hand raise", "Move to pickup position", "Ready for pickup"),
    "CLOSE": ("Thumb up", "Close gripper", "Holding item"),
    "RELEASE": ("Thumb down", "Open gripper", "Item released"),
    "TURN_TO_RECIPIENT": ("Victory", "Turn toward recipient", "At recipient"),
    "HANDOFF": ("OK", "Open gripper", "Handoff complete"),
    "TURN_BACK": ("Crossed arms", "Turn back", "Holding item again"),
}


class PickupController(Node):

    def __init__(self):
        super().__init__("pickup_controller")

        # Safety: robot motion is disabled by default.
        self.declare_parameter("enable_motion", False)

        # Must be calibrated on the real robot.
        self.declare_parameter(
            "close_position",
            float("nan")
        )

        self.declare_parameter(
            "duration_seconds",
            3.0
        )

        self.declare_parameter(
            "joint_name",
            "joint_gripper_finger_left"
        )

        self.declare_parameter(
            "action_name",
            "/stretch_controller/follow_joint_trajectory"
        )

        self.enabled = bool(
            self.get_parameter("enable_motion").value
        )

        self.close_position = float(
            self.get_parameter("close_position").value
        )

        self.duration = float(
            self.get_parameter("duration_seconds").value
        )

        self.joint_name = str(
            self.get_parameter("joint_name").value
        )

        self.declare_parameter("hand_raise_mode", False)
        self.declare_parameter("ready_joints", [*READY_ARM_JOINTS[:3], self.joint_name])
        self.ready_joints = self.get_parameter("ready_joints").value
        self.declare_parameter("ready_position", [float("nan")] * len(self.ready_joints))
        self.declare_parameter(
            "ready_approach_position", [float("nan")] * len(self.ready_joints)
        )
        self.hand_raise_mode = self.get_parameter("hand_raise_mode").value
        self.ready_position = self.get_parameter("ready_position").value
        self.ready_approach_position = self.get_parameter("ready_approach_position").value
        self.state = PickupState.IDLE
        self.busy = False
        self.declare_parameter("enable_release", False)
        self.declare_parameter("release_position", float("nan"))
        self.declare_parameter("enable_delivery_demo", False)
        self.delivery_demo = self.get_parameter("enable_delivery_demo").value
        self.enable_release = (
            self.get_parameter("enable_release").value or self.delivery_demo
        )
        self.release_position = self.get_parameter("release_position").value
        if self.enabled and self.enable_release and not (
            math.isfinite(self.release_position)
            and math.isfinite(self.close_position)
            and self.release_position > self.close_position
            and math.isfinite(self.duration)
            and self.duration > 0
        ):
            raise ValueError("Configure calibrated close and release positions and a positive duration.")

        # Connect to the Stretch trajectory controller.
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            str(self.get_parameter("action_name").value)
        )

        # Subscribe to gesture recognition events.
        self.subscription = self.create_subscription(
            String,
            "/delivery/handover_gesture",
            self.on_gesture,
            10
        )

        if self.hand_raise_mode:
            self.hand_raise_subscription = self.create_subscription(
                String, "/delivery/request", self.on_hand_raise, 10
            )

        # Explicitly enable one pickup attempt in manual mode.
        self.arm_service = self.create_service(
            Trigger,
            "/delivery/arm_pickup",
            self.arm
        )

        self.state_publisher = self.create_publisher(String, "/delivery/state", 1)
        self.activity_publisher = self.create_publisher(
            String, "/delivery/activity",
            QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.state_timer = self.create_timer(0.2, self.publish_state)
        self.publish_state()

        self.get_logger().info(
            f"Pickup controller ready. "
            f"Motion enabled: {self.enabled}. "
            "DISARMED."
        )

    def publish_state(self):
        self.state_publisher.publish(
            String(data="BUSY" if self.busy else self.state.name)
        )

    def publish_activity(self, stage, outcome):
        details = STAGE_ACTIVITY.get(stage)
        if details is None:
            return
        gesture, action, completed = details
        if outcome == "completed":
            detail = completed if self.enabled else f"{completed} (simulated)"
        elif outcome == "started":
            detail = f"{action} ..."
        else:
            detail = f"{action} failed"
        self.activity_publisher.publish(String(data=f"{gesture} · {detail}"))

    def arm(self, request, response):
        """Allow exactly one thumbs-up pickup attempt."""

        if self.hand_raise_mode:
            response.success = False
            response.message = "Raise your hand to prepare pickup."
        elif self.busy:
            response.success = False
            response.message = (
                "Motion in progress; cannot arm."
            )

        elif self.state not in (PickupState.IDLE, PickupState.READY):
            response.success = False
            response.message = (
                "Already triggered once; restart node to reset."
            )

        elif (
            self.enabled
            and not math.isfinite(self.close_position)
        ):
            response.success = False
            response.message = (
                "Set calibrated close_position "
                "before enabling motion."
            )

        elif self.enabled and (not math.isfinite(self.duration) or self.duration <= 0):
            response.success = False
            response.message = (
                "duration_seconds must be positive."
            )

        elif (
            self.enabled
            and not self.client.server_is_ready()
        ):
            response.success = False
            response.message = (
                "Stretch trajectory action server unavailable."
            )

        else:
            self.state = PickupState.READY
            self.publish_state()

            response.success = True
            response.message = (
                "Armed for ONE thumbs-up. "
                "Clear hands from gripper."
            )

        self.get_logger().info(response.message)

        return response

    def on_hand_raise(self, message):
        if not message.data.startswith("hand_raise:"):
            return
        if self.busy or self.state != PickupState.IDLE:
            return

        if not self.enabled:
            self.complete_stage("READY")
            return

        if (
            self.joint_name not in self.ready_joints
            or len(set(self.ready_joints)) != len(self.ready_joints)
            or not set(self.ready_joints).issubset((*READY_ARM_JOINTS, self.joint_name))
            or len(self.ready_position) != len(self.ready_joints)
            or not all(math.isfinite(position) for position in self.ready_position)
            or not math.isfinite(self.close_position)
            or not math.isfinite(self.duration)
            or self.duration <= 0
        ):
            self.get_logger().error(
                "Configure valid ready joints, calibrated positions, and a positive duration."
            )
            return

        if not self.client.server_is_ready():
            self.publish_activity("READY", "failed")
            self.get_logger().error("Stretch action server unavailable. No motion sent.")
            return

        positions = [self.ready_position]
        if not all(math.isnan(position) for position in self.ready_approach_position):
            if len(self.ready_approach_position) != len(self.ready_joints) or not all(
                math.isfinite(position) for position in self.ready_approach_position
            ):
                self.get_logger().error("Configure one finite approach position per ready joint.")
                return
            positions.insert(0, self.ready_approach_position)
        self.send_trajectory("READY", self.ready_joints, positions)

    def on_gesture(self, message):
        """Handle a confirmed gesture event."""

        gesture = message.data
        if gesture == "OK_Sign" and self.delivery_demo:
            if self.busy:
                self.get_logger().info("OK detected. Wait for the current motion to finish.")
            elif self.state == PickupState.AT_RECIPIENT:
                self.start_gesture_action(
                    "HANDOFF", [self.joint_name], [[self.release_position]]
                )
            elif self.state == PickupState.HANDOFF_COMPLETE:
                self.get_logger().info("OK detected. Handoff already complete.")
            else:
                self.get_logger().info("OK detected. The controller is not waiting for an OK.")
            return

        if self.busy:
            return

        if gesture == "Thumb_Up" and self.state == PickupState.READY:
            self.start_gesture_action("CLOSE", [self.joint_name], [[self.close_position]])
        elif gesture == "Thumb_Down" and self.state == PickupState.HOLDING and self.enable_release:
            self.start_gesture_action("RELEASE", [self.joint_name], [[self.release_position]])
        elif self.delivery_demo:
            if gesture == "Victory" and self.state == PickupState.HOLDING:
                self.start_turn("TURN_TO_RECIPIENT", math.pi / 2)
            elif gesture == "Crossed_Arms" and self.state == PickupState.AT_RECIPIENT:
                self.start_turn("TURN_BACK", -math.pi / 2)

    def start_turn(self, stage, quarter_turn):
        # Position-mode base goals are relative. Use two increments to avoid wrapping at pi.
        self.start_gesture_action(
            stage, ["rotate_mobile_base"], [[quarter_turn], [quarter_turn]], velocity=0.40
        )

    def start_gesture_action(self, stage, joints, positions, velocity=None):
        if not self.enabled:
            message = {
                "CLOSE": "Thumb_Up received; WOULD CLOSE GRIPPER.",
                "RELEASE": "Thumb_Down received; WOULD OPEN GRIPPER.",
            }.get(stage, f"WOULD EXECUTE {stage}.")
            self.get_logger().info(f"DRY RUN: {message} No motion sent.")
            self.complete_stage(stage)
            return

        if not self.client.server_is_ready():
            self.publish_activity(stage, "failed")
            self.get_logger().error(f"Stretch action server unavailable. No {stage} sent.")
            return

        if velocity is not None:
            # A partial turn has an unknown heading. Prevent follow-up gestures until reset.
            self.state = PickupState.TURN_UNCONFIRMED
        elif stage == "CLOSE":
            self.state = PickupState.COMPLETE
        self.send_trajectory(stage, joints, positions, velocity=velocity)

    def complete_stage(self, stage):
        if stage == "READY":
            self.state = PickupState.READY
            message = "Pickup ready. Waiting for Thumb_Up."
        elif stage == "CLOSE":
            self.state = PickupState.HOLDING
            message = "PICKUP CLOSE SUCCEEDED."
            if self.delivery_demo:
                message += " Waiting for Victory to turn or Thumb_Down to release."
            elif self.enable_release:
                message += " Waiting for Thumb_Down to release."
        elif stage == "RELEASE":
            self.state = PickupState.READY if self.delivery_demo else PickupState.COMPLETE
            message = "PICKUP RELEASE SUCCEEDED."
            if self.delivery_demo:
                message += " Waiting for Thumb_Up to pick up again."
        elif stage == "TURN_TO_RECIPIENT":
            self.state = PickupState.AT_RECIPIENT
            message = "At recipient. Waiting for OK_Sign or Crossed_Arms."
        elif stage == "HANDOFF":
            self.state = PickupState.HANDOFF_COMPLETE
            message = "Handoff complete. Gripper opened."

        elif stage == "TURN_BACK":
            self.state = PickupState.HOLDING
            message = (
                "Return turn complete. Gripper remains closed. "
                "Waiting for Victory to resend or Thumb_Down to release."
            )

        else:
            self.state = PickupState.COMPLETE
            message = "Delivery complete."
        self.publish_state()
        self.publish_activity(stage, "completed")
        prefix = "" if self.enabled else "DRY RUN: "
        self.get_logger().info(prefix + message)

    def send_trajectory(self, stage, joints, positions, velocity=None):

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = joints

        duration = self.duration if velocity is None else 30.0
        for index, target in enumerate(positions, start=1):
            point = JointTrajectoryPoint()
            point.positions = target
            if velocity is not None:
                point.velocities = [velocity]
            seconds, remainder = divmod(round(index * duration * 1_000_000_000), 1_000_000_000)
            point.time_from_start.sec = seconds
            point.time_from_start.nanosec = remainder
            goal.trajectory.points.append(point)

        self.busy = True
        self.publish_state()
        self.publish_activity(stage, "started")

        self.get_logger().info(
            f"Sending pickup {stage} trajectory."
        )

        try:
            future = self.client.send_goal_async(goal)

            future.add_done_callback(
                lambda response: self.on_goal_response(response, stage)
            )

        except Exception as exc:
            self.busy = False
            self.publish_state()
            self.publish_activity(stage, "failed")

            self.get_logger().error(
                f"Could not send goal: {exc}"
            )

    def on_goal_response(self, future, stage):
        """Check whether Stretch accepted the trajectory."""

        try:
            handle = future.result()

            if not handle.accepted:
                self.busy = False
                self.publish_state()
                self.publish_activity(stage, "failed")

                self.get_logger().error(
                    f"Pickup {stage} goal rejected."
                )
                return

            self.get_logger().info(
                f"Pickup {stage} goal accepted; waiting for result."
            )

            result_future = handle.get_result_async()

            result_future.add_done_callback(
                lambda result: self.on_result(result, stage)
            )

        except Exception as exc:
            self.busy = False
            self.publish_state()
            self.publish_activity(stage, "failed")

            self.get_logger().error(
                f"Goal response failure: {exc}"
            )

    def on_result(self, future, stage):
        """Report final trajectory result."""

        self.busy = False

        try:
            outcome = future.result()

            result = outcome.result

            success = (
                outcome.status == GoalStatus.STATUS_SUCCEEDED
                and result.error_code
                == FollowJointTrajectory.Result.SUCCESSFUL
            )

            if success:
                self.complete_stage(stage)
            else:
                self.publish_state()
                self.publish_activity(stage, "failed")
                self.get_logger().error(
                    f"PICKUP {stage} FAILED: "
                    f"status={outcome.status}, "
                    f"error_code={result.error_code}, "
                    f"error_string={result.error_string!r}"
                )

        except Exception as exc:
            self.publish_state()
            self.publish_activity(stage, "failed")
            self.get_logger().error(
                f"Could not read action result: {exc}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = PickupController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
