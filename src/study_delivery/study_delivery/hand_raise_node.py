import time

import cv2
import numpy as np
from ultralytics import YOLO

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from study_delivery.demo_feedback import (
    BODY_PREVIEW, SELECTION_QOS, SHIRT_COLORS, SHIRT_SELECTION,
    PreviewPublisher, matches_shirt_color, shirt_sample_bounds,
)


STATE_TIMEOUT = 1.0
MAX_FRAME_GAP = 0.5


class HandRaiseNode(Node):
    def __init__(self):
        super().__init__("hand_raise_detector")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("image_topic", "")
        self.declare_parameter("enable_delivery_demo", False)
        self.declare_parameter("shirt_color_test", False)
        self.declare_parameter("require_shirt_color", False)
        self.declare_parameter("dashboard_preview", False)
        self.require_shirt_color = self.get_parameter("require_shirt_color").value
        self.shirt_color = None
        self.dashboard_preview = (
            PreviewPublisher(self, BODY_PREVIEW)
            if self.get_parameter("dashboard_preview").value else None
        )
        self.delivery_demo = self.get_parameter("enable_delivery_demo").value
        self.shirt_color_test = self.get_parameter("shirt_color_test").value
        self.delivery_state = None
        self.state_received_at = None
        self.phase_revision = 0

        if self.require_shirt_color:
            self.color_subscription = self.create_subscription(
                String, SHIRT_SELECTION, self.on_shirt_selection, SELECTION_QOS
            )
        if self.delivery_demo:
            self.state_subscription = self.create_subscription(
                String, "/delivery/state", self.on_delivery_state, 1
            )
        if self.shirt_color_test:
            self.get_logger().info("Shirt-color test enabled. Gesture publishing is disabled.")
        else:
            self.request_publisher = self.create_publisher(String, "/delivery/request", 10)
            if self.delivery_demo:
                self.crossed_arms_publisher = self.create_publisher(
                    String, "/delivery/handover_gesture", 10
                )

    def on_shirt_selection(self, message):
        if self.shirt_color is None and message.data in SHIRT_COLORS:
            self.shirt_color = message.data
            self.phase_revision += 1

    def on_delivery_state(self, message):
        now = time.monotonic()
        if self.active_state(now) != message.data:
            self.phase_revision += 1
        self.delivery_state = message.data
        self.state_received_at = now

    def active_state(self, now):
        if not self.delivery_demo:
            return "STANDALONE"
        if self.state_received_at is None:
            return "WAITING FOR STATE"
        if now - self.state_received_at >= STATE_TIMEOUT:
            return "STALE STATE"
        return self.delivery_state

    def detection_mode(self, state):
        if self.shirt_color_test:
            return "SHIRT COLOR TEST"
        if state in ("STANDALONE", "IDLE"):
            if self.require_shirt_color and self.shirt_color is None:
                return "WAITING FOR SHIRT COLOR"
            return "HAND RAISE"
        if state == "AT_RECIPIENT":
            return "CROSSED ARMS"
        return "PAUSED"

    def publish_request(self, request_count):
        message = String()
        message.data = f"hand_raise:{request_count}"
        self.request_publisher.publish(message)
        self.get_logger().info(f"Published {message.data} on /delivery/request")


def image_to_bgr(msg):
    """Convert a raw ROS color image, accounting for row padding."""
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"Unsupported camera encoding: {msg.encoding}")
    if msg.height <= 0 or msg.width <= 0 or msg.step < msg.width * 3:
        raise ValueError("Invalid color image dimensions or row stride")
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    frame = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding == "rgb8":
        frame = frame[:, :, ::-1]
    return frame.copy()


def has_crossed_forearms(points, scores):
    """Detect crossed arms using shoulders and wrists."""
    return not crossed_pose_failures(points, scores)


def crossed_pose_failures(points, scores):
    """Return the pose checks that prevented a crossed-arms match."""
    if points is None:
        return ("SHOW ONE PERSON AND BOTH WRISTS",)

    # Only require shoulders and wrists.
    required = (5, 6, 9, 10)

    if any(not scores[i] >= 0.25 for i in required):
        return ("SHOW BOTH SHOULDERS AND WRISTS",)

    left_shoulder = points[5]
    right_shoulder = points[6]

    left_wrist = points[9]
    right_wrist = points[10]

    shoulder_width = abs(
        left_shoulder[0] - right_shoulder[0]
    )

    if shoulder_width < 10:
        return ("FACE THE CAMERA WITH BOTH SHOULDERS VISIBLE",)

    center_x, shoulder_y = (
        left_shoulder + right_shoulder
    ) / 2

    direction = np.sign(
        left_shoulder[0] - right_shoulder[0]
    )

    # Accept wrists near the center even if the pose model places them
    # slightly on their original side, as can happen with overlapping arms.
    tolerance = 0.35 * shoulder_width

    left_crossed = (
        (left_wrist[0] - center_x) * direction
        < tolerance
    )

    right_crossed = (
        (right_wrist[0] - center_x) * direction
        > -tolerance
    )

    # Allow a high X or a low cross while still bounding wrist height.
    vertical_valid = all(
        shoulder_y - 0.9 * shoulder_width
        < wrist[1]
        < shoulder_y + 1.9 * shoulder_width
        for wrist in (left_wrist, right_wrist)
    )

    failures = []
    if not left_crossed and not right_crossed:
        failures.append("MOVE BOTH WRISTS TOWARD CHEST CENTER")
    elif not left_crossed:
        failures.append("MOVE LEFT WRIST TOWARD CHEST CENTER")
    elif not right_crossed:
        failures.append("MOVE RIGHT WRIST TOWARD CHEST CENTER")
    if not vertical_valid:
        failures.append("KEEP BOTH WRISTS NEAR CHEST HEIGHT")
    return tuple(failures)


def hand_raise_observation(points, scores, frame_height):
    """Return True for raised, False for lowered, or None for unclear."""
    margin = frame_height * 0.04
    visible_arms = 0
    for shoulder, wrist in ((5, 9), (6, 10)):
        if scores[shoulder] >= 0.5 and scores[wrist] >= 0.5:
            visible_arms += 1
            if points[wrist, 1] < points[shoulder, 1] - margin:
                return True
    return False if visible_arms == 2 else None


def show_shirt_sample(frame, annotated_frame, points, scores):
    bounds, status = shirt_sample_bounds(frame, points, scores)
    if bounds is None:
        return status
    x0, y0, x1, y1 = bounds
    blue, green, red = np.median(frame[y0:y1, x0:x1], axis=(0, 1)).astype(int)
    cv2.rectangle(annotated_frame, (x0, y0), (x1, y1), (255, 255, 255), 2)
    return f"SHIRT SAMPLE RGB: {red}, {green}, {blue}"


def run_detection(node):
    model = YOLO("yolo11n-pose.pt")
    image_topic = node.get_parameter("image_topic").value
    camera = None
    subscription = None
    latest_image = None
    last_frame_at = None
    last_preview = np.zeros((180, 640, 3), dtype=np.uint8)
    last_phase = None
    raised_since = lowered_since = crossed_since = None
    raised_reported = crossed_reported = False
    request_count = 0

    def reset_holds():
        nonlocal raised_since, lowered_since, crossed_since, raised_reported, crossed_reported
        raised_since = lowered_since = crossed_since = None
        raised_reported = crossed_reported = False

    def receive_image(msg):
        nonlocal latest_image
        latest_image = (msg, time.monotonic())

    def current_phase(now):
        return node.active_state(now), node.phase_revision

    def preview(frame, state, mode, status, confirmed=False):
        frame = frame.copy()
        color = (0, 255, 0) if confirmed else (0, 200, 255)
        for y, label, text_color in (
            (30, status, color),
            (58, f"State: {state} | Mode: {mode}", (255, 255, 255)),
            (86, f"Requests: {request_count}", (255, 255, 255)),
        ):
            cv2.putText(frame, label, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, text_color, 2)
        if node.dashboard_preview is not None:
            node.dashboard_preview.publish(frame)
            return False
        cv2.imshow("Hand Raise Demo", frame)
        return cv2.waitKey(1) & 0xFF == ord("q")

    try:
        if image_topic:
            subscription = node.create_subscription(
                Image, image_topic, receive_image,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            node.get_logger().info(f"Waiting for color images on {image_topic}")
        else:
            camera_index = node.get_parameter("camera_index").value
            camera = cv2.VideoCapture(camera_index)
            if not camera.isOpened():
                raise RuntimeError(f"Cannot open webcam at index {camera_index}.")

        while rclpy.ok():
            if subscription is not None:
                rclpy.spin_once(node, timeout_sec=0.2 if latest_image is None else 0.0)
                frame = None
                if latest_image is not None:
                    image, frame_at = latest_image
                    latest_image = None
                    frame = cv2.rotate(image_to_bgr(image), cv2.ROTATE_90_CLOCKWISE)
            else:
                rclpy.spin_once(node, timeout_sec=0.0)
                ok, frame = camera.read()
                frame_at = time.monotonic()
                if not ok:
                    node.get_logger().warning("Cannot read webcam frame. Exiting.")
                    break

            now = time.monotonic()
            phase = current_phase(now)
            state = phase[0]
            mode = node.detection_mode(state)
            if phase != last_phase:
                reset_holds()
                last_phase = phase

            gap = (frame_at if frame is not None else now) - last_frame_at if last_frame_at is not None else 0
            if gap > MAX_FRAME_GAP:
                reset_holds()
                node.get_logger().warning(
                    f"Camera frame gap {gap:.2f}s in {state}; gesture holds reset.",
                    throttle_duration_sec=2.0,
                )
                last_frame_at = None

            if frame is None:
                if preview(last_preview, state, mode, "WAITING FOR CAMERA FRAME"):
                    break
                continue

            last_frame_at = frame_at
            status = "GESTURE DETECTION PAUSED"
            confirmed = False
            if mode == "WAITING FOR SHIRT COLOR":
                status = "CHOOSE SHIRT COLOR"
            if mode in ("PAUSED", "WAITING FOR SHIRT COLOR"):
                last_preview = frame
            else:
                result = model.predict(
                    frame, verbose=False, save=False, save_txt=False, save_crop=False
                )[0]
                last_preview = result.plot()

                # Service state updates that arrived during inference before using this pose.
                if node.delivery_demo:
                    rclpy.spin_once(node, timeout_sec=0.0)
                    if subscription is not None:
                        rclpy.spin_once(node, timeout_sec=0.0)
                now = time.monotonic()
                updated_phase = current_phase(now)
                if updated_phase != phase:
                    reset_holds()
                    last_phase = updated_phase
                    state = updated_phase[0]
                    mode = node.detection_mode(state)
                    if preview(last_preview, state, mode, "WAITING FOR A NEW POSE"):
                        break
                    continue

                points = scores = None
                keypoints = result.keypoints
                people = len(keypoints) if keypoints is not None else 0
                if people == 1 and keypoints.conf is not None:
                    points = keypoints.xy[0].cpu().numpy()
                    scores = keypoints.conf[0].cpu().numpy()

                if mode == "SHIRT COLOR TEST":
                    status = show_shirt_sample(frame, last_preview, points, scores)
                elif mode == "CROSSED ARMS":
                    failures = crossed_pose_failures(points, scores)
                    crossed = not failures
                    if crossed:
                        if crossed_since is None:
                            crossed_since = frame_at
                        elapsed = frame_at - crossed_since
                        if not crossed_reported and elapsed >= 1.0:
                            node.crossed_arms_publisher.publish(String(data="Crossed_Arms"))
                            node.get_logger().info("Published Crossed_Arms on /delivery/handover_gesture")
                            crossed_reported = True
                        status = (
                            "CROSSED ARMS DETECTED" if crossed_reported
                            else f"HOLD CROSSED ARMS: {elapsed:.1f}/1.0s"
                        )
                        confirmed = crossed_reported
                    else:
                        crossed_since = None
                        crossed_reported = False
                        status = failures[0]

                    visibility = (
                        ", ".join(f"{name}={scores[i]:.2f}" for name, i in (
                            ("left shoulder", 5), ("right shoulder", 6),
                            ("left wrist", 9), ("right wrist", 10),
                        )) if scores is not None else "unavailable"
                    )
                    node.get_logger().info(
                        f"Crossed pose={crossed}, people={people}, "
                        f"shoulder/wrist confidence: {visibility}, "
                        f"pose checks: {', '.join(failures) or 'passed'}",
                        throttle_duration_sec=2.0,
                    )
                else:
                    observation = (
                        hand_raise_observation(points, scores, frame.shape[0])
                        if points is not None else None
                    )
                    status = "SHOW ONE PERSON AND BOTH WRISTS"
                    if node.require_shirt_color and people == 1:
                        bounds, status_hint = shirt_sample_bounds(frame, points, scores)
                        if bounds is None:
                            observation, status = None, status_hint
                        else:
                            x0, y0, x1, y1 = bounds
                            match = matches_shirt_color(frame[y0:y1, x0:x1], node.shirt_color)
                            color = (60, 210, 90) if match else (60, 70, 240)
                            cv2.rectangle(last_preview, (x0, y0), (x1, y1), color, 2)
                            if not match:
                                observation = None
                                status = f"SHIRT DOES NOT MATCH {node.shirt_color.upper()}"
                    if observation is True:
                        lowered_since = None
                        if raised_since is None:
                            raised_since = frame_at
                        elapsed = frame_at - raised_since
                        if not raised_reported and elapsed >= 1.0:
                            raised_reported = True
                            request_count += 1
                            node.publish_request(request_count)
                        status = (
                            "REQUEST SENT - LOWER BOTH HANDS" if raised_reported
                            else f"RAISING: {elapsed:.1f}/1.0s"
                        )
                        confirmed = raised_reported
                    elif observation is False:
                        raised_since = None
                        if lowered_since is None:
                            lowered_since = frame_at
                        if frame_at - lowered_since >= 0.5:
                            raised_reported = False
                        status = "LOWER BOTH HANDS TO RESET" if raised_reported else "RAISE A HAND"
                    else:
                        raised_since = lowered_since = None

            if preview(last_preview, state, mode, status, confirmed):
                break
    finally:
        if camera is not None:
            camera.release()
        if subscription is not None:
            node.destroy_subscription(subscription)
        if node.dashboard_preview is None:
            cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HandRaiseNode()
        run_detection(node)
    except KeyboardInterrupt:
        pass  # Ctrl+C exit
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
