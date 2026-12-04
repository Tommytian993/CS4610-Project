"""Desktop dashboard for the PassIT delivery demo."""

from collections import deque
import time
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from study_delivery.demo_feedback import (
    BODY_PREVIEW, HAND_PREVIEW, PREVIEW_QOS, SELECTION_QOS, SHIRT_COLORS, SHIRT_SELECTION,
)


WINDOW_BG = "#edf2f6"
TEXT = "#182c3a"
VIDEO_BG = "#142430"
PANEL_WIDTH = 430
PANEL_HEIGHT = 340
STATES = {
    "IDLE": "Waiting for hand raise",
    "READY": "Ready for pickup",
    "HOLDING": "Holding item",
    "BUSY": "Action in progress",
    "AT_RECIPIENT": "At recipient",
    "HANDOFF_COMPLETE": "Handoff complete",
    "COMPLETE": "Complete",
    "TURN_UNCONFIRMED": "Turn unconfirmed",
}


class Dashboard(Node):
    def __init__(self, root):
        super().__init__("delivery_dashboard")
        self.root = root
        self.declare_parameter("enable_motion", False)
        live = self.get_parameter("enable_motion").value
        self.state = None
        self.state_at = None
        self.selected_color = None
        self.frames = {}
        self.photos = {}
        self.activity = deque(maxlen=5)
        self.color_publisher = self.create_publisher(String, SHIRT_SELECTION, SELECTION_QOS)
        self.create_subscription(String, "/delivery/state", self.on_state, 1)
        self.create_subscription(
            String, "/delivery/activity", self.on_activity,
            QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        root.title("PassIT Delivery")
        root.protocol("WM_DELETE_WINDOW", root.quit)
        root.configure(background=WINDOW_BG)
        root.resizable(False, False)
        layout = tk.Frame(root, padx=18, pady=14, background=WINDOW_BG)
        layout.grid(sticky="nsew")
        header = tk.Frame(layout, background=WINDOW_BG)
        header.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        tk.Label(header, text="PassIT Delivery", font=("TkDefaultFont", 20, "bold"),
                 fg=TEXT, bg=WINDOW_BG).pack(side="left")
        tk.Label(header, text="Live motion" if live else "Dry run",
                 fg="#9b302a" if live else "#28654f", bg=WINDOW_BG,
                 font=("TkDefaultFont", 11, "bold")).pack(side="right")

        controls = ttk.Frame(layout, padding=(12, 8))
        controls.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(0, 10))
        ttk.Label(controls, text="Shirt color").pack(side="left")
        self.color_option = ttk.Combobox(controls, values=SHIRT_COLORS, width=11, state="readonly")
        self.color_option.pack(side="left", padx=8)
        self.confirm = ttk.Button(controls, text="Confirm", command=self.select_color, state="disabled")
        self.confirm.pack(side="left")
        self.color_option.bind("<<ComboboxSelected>>", lambda _event: self.confirm.state(["!disabled"]))
        self.state_label = ttk.Label(controls, text="Waiting for controller",
                                     font=("TkDefaultFont", 12, "bold"), foreground=TEXT)
        self.state_label.pack(side="right")

        self.panels = {}
        for column, (topic, title) in enumerate((
            (BODY_PREVIEW, "Body gestures"), (HAND_PREVIEW, "Hand gestures"),
        )):
            panel = ttk.LabelFrame(layout, text=title, padding=5)
            panel.grid(row=2, column=column, padx=(0, 5) if column == 0 else (5, 0))
            preview = tk.Label(panel, bg=VIDEO_BG, fg="white", text="Waiting for camera")
            preview.place(x=0, y=0, relwidth=1, relheight=1)
            panel.configure(width=PANEL_WIDTH, height=PANEL_HEIGHT)
            panel.grid_propagate(False)
            self.panels[topic] = preview
            self.create_subscription(
                CompressedImage, topic, lambda message, source=topic: self.on_frame(source, message),
                PREVIEW_QOS,
            )

        history = ttk.LabelFrame(layout, text="Recent actions", padding=(10, 7))
        history.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(9, 0))
        self.history = tk.Listbox(history, height=5, bg="white", fg=TEXT,
                                  relief="flat", highlightthickness=0, activestyle="none")
        self.history.pack(fill="x")
        self.history.insert("end", "Choose the shirt color to enable hand-raise pickup.")
        self.root.after(40, self.refresh)

    def select_color(self):
        color = self.color_option.get()
        if self.selected_color is None and color in SHIRT_COLORS:
            self.selected_color = color
            self.color_publisher.publish(String(data=color))
            self.color_option.configure(state="disabled")
            self.confirm.state(["disabled"])
            self.add_activity(f"Shirt color selected · {color}")

    def on_state(self, message):
        self.state = message.data
        self.state_at = time.monotonic()

    def on_activity(self, message):
        self.add_activity(message.data)

    def add_activity(self, text):
        self.activity.appendleft(text)
        self.history.delete(0, "end")
        for entry in self.activity:
            self.history.insert("end", entry)

    def on_frame(self, topic, message):
        self.frames[topic] = (message.data, time.monotonic())

    def refresh(self):
        if not rclpy.ok():
            self.root.quit()
            return
        for _ in range(8):
            rclpy.spin_once(self, timeout_sec=0.0)
        now = time.monotonic()
        state_text = "Waiting for controller"
        if self.state_at is not None:
            if now - self.state_at > 1.0:
                state_text = "Controller disconnected"
            elif self.state == "IDLE" and self.selected_color is None:
                state_text = "Waiting for shirt color"
            else:
                state_text = STATES.get(self.state, self.state)
        self.state_label.configure(text=state_text)

        for topic, panel in self.panels.items():
            frame = self.frames.get(topic)
            if frame is None:
                continue
            encoded, received = frame
            if now - received > 1.5:
                panel.configure(image="", text="Waiting for camera")
                self.photos.pop(topic, None)
                self.frames.pop(topic)
            elif topic not in self.photos or received != self.photos[topic][0]:
                if not encoded:
                    continue
                image = cv2.imdecode(np.frombuffer(encoded, dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    continue
                height, width = image.shape[:2]
                scale = min((PANEL_WIDTH - 12) / width, (PANEL_HEIGHT - 32) / height)
                image = cv2.resize(image, (round(width * scale), round(height * scale)))
                image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                height, width = image.shape[:2]
                ppm = f"P6\n{width} {height}\n255\n".encode() + image.tobytes()
                photo = tk.PhotoImage(data=ppm, format="PPM")
                self.photos[topic] = (received, photo)
                panel.configure(image=photo, text="")
        self.root.after(40, self.refresh)


def main(args=None):
    rclpy.init(args=args)
    root = None
    node = None
    try:
        root = tk.Tk()
        node = Dashboard(root)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if root is not None:
            root.destroy()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
