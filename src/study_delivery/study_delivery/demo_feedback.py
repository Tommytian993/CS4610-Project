"""Shared camera preview transport and shirt-color sampling for the demo."""

import time

import cv2
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


BODY_PREVIEW = "/delivery/preview/body"
HAND_PREVIEW = "/delivery/preview/hand"
SHIRT_SELECTION = "/delivery/shirt_color"
SHIRT_COLORS = ("Black", "White", "Gray", "Red", "Orange", "Yellow", "Green", "Blue", "Purple")
PREVIEW_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
SELECTION_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PreviewPublisher:
    """Keep camera feedback at ten frames per second per stream."""

    def __init__(self, node, topic):
        self.publisher = node.create_publisher(CompressedImage, topic, PREVIEW_QOS)
        self.last_published = None

    def publish(self, frame):
        now = time.monotonic()
        if self.last_published is not None and now - self.last_published < 0.1:
            return
        self.last_published = now

        height, width = frame.shape[:2]
        scale = min(1.0, 640 / max(width, height))
        if scale < 1.0:
            frame = cv2.resize(frame, (round(width * scale), round(height * scale)),
                               interpolation=cv2.INTER_AREA)
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if ok:
            self.publisher.publish(CompressedImage(format="jpeg", data=data.tobytes()))


def shirt_sample_bounds(frame, points, scores):
    """Find a small patch below the middle of two visible shoulders."""
    if points is None or not all(scores[i] >= 0.5 for i in (5, 6)):
        return None, "SHOW BOTH SHOULDERS"
    left, right = points[5:7]
    width = abs(left[0] - right[0])
    if width < 10:
        return None, "FACE THE CAMERA"
    x, y = (left + right) / 2
    height, frame_width = frame.shape[:2]
    x0, x1 = max(0, int(x - width * 0.12)), min(frame_width, int(x + width * 0.12))
    y0, y1 = max(0, int(y + width * 0.25)), min(height, int(y + width * 0.48))
    if x1 - x0 < 4 or y1 - y0 < 4:
        return None, "SHOW UPPER TORSO"
    return (x0, y0, x1, y1), ""


def matches_shirt_color(sample, color):
    """Require a majority of the sampled fabric pixels to match the selection."""
    hue, saturation, value = cv2.split(cv2.cvtColor(sample, cv2.COLOR_BGR2HSV))
    if color == "Black":
        match = value < 55
    elif color == "White":
        match = (saturation < 55) & (value >= 180)
    elif color == "Gray":
        match = (saturation < 55) & (value >= 55) & (value < 180)
    else:
        hues = {
            "Orange": (9, 22), "Yellow": (23, 37), "Green": (38, 84),
            "Blue": (85, 128), "Purple": (129, 169),
        }
        if color == "Red":
            hue_match = (hue <= 8) | (hue >= 170)
        else:
            low, high = hues[color]
            hue_match = (hue >= low) & (hue <= high)
        match = hue_match & (saturation >= 55) & (value >= 55)
    return np.mean(match) >= 0.55
