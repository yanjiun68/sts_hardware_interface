#!/usr/bin/env python3
"""Publish bounded, live roll and pitch targets to the gimbal controller."""

import argparse
import json
import math
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINTS = ("roll_joint", "pitch_joint")
DEFAULT_CONTROLLER_TOPIC = "/arm_controller/joint_trajectory"
DEFAULT_JOINT_STATES_TOPIC = "/joint_states"
FEEDBACK_TIMEOUT_SEC = 0.5


def clamp(value, lower, upper):
    """Keep a requested angle inside the model's joint limits."""
    return max(lower, min(upper, value))


def make_trajectory(roll, pitch):
    """Build an immediate two-axis trajectory with names matching positions."""
    message = JointTrajectory()
    message.joint_names = list(JOINTS)
    point = JointTrajectoryPoint()
    point.positions = [float(roll), float(pitch)]
    # A zero stamp and zero duration mean the controller applies this target now.
    point.time_from_start.sec = 0
    point.time_from_start.nanosec = 0
    message.points = [point]
    return message


def read_joint_limits():
    """Read limits exported from the nominal gimbal URDF at package build time."""
    share = get_package_share_directory("gimbal_v4_description")
    path = f"{share}/config/joint_limits.yaml"
    # The description package writes this YAML as JSON, which is valid YAML and
    # lets this small UI avoid adding a separate YAML parser dependency.
    with open(path, "r", encoding="utf-8") as limits_file:
        limits = json.load(limits_file)

    for joint in JOINTS:
        values = limits[joint]
        lower = float(values["lower"])
        upper = float(values["upper"])
        if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
            raise ValueError(f"Invalid limits for {joint} in {path}")
        limits[joint] = (lower, upper)
    return limits


class GimbalKnobNode(Node):
    """ROS endpoint for state feedback and trajectory publishing."""

    def __init__(self, limits, controller_topic, joint_states_topic):
        super().__init__("gimbal_knob")
        self.limits = limits
        self.controller_topic = controller_topic
        self.joint_states_topic = joint_states_topic
        self._feedback_lock = threading.Lock()
        self._positions = {}
        self._feedback_times = {}
        self.publisher = self.create_publisher(
            JointTrajectory, controller_topic, 10
        )
        self.subscription = self.create_subscription(
            JointState, joint_states_topic, self._on_joint_state, 10
        )
        self.get_logger().info(
            f"Publishing {controller_topic}; reading feedback from {joint_states_topic}"
        )

    def _on_joint_state(self, message):
        received_at = time.monotonic()
        with self._feedback_lock:
            for name, position in zip(message.name, message.position):
                if name not in JOINTS:
                    continue
                value = float(position)
                if math.isfinite(value):
                    self._positions[name] = value
                    self._feedback_times[name] = received_at

    def feedback(self):
        """Return latest measured positions and whether both are fresh."""
        now = time.monotonic()
        with self._feedback_lock:
            positions = dict(self._positions)
            ages = {
                joint: now - self._feedback_times[joint]
                for joint in JOINTS if joint in self._feedback_times
            }
        fresh = all(joint in positions and ages.get(joint, math.inf) <= FEEDBACK_TIMEOUT_SEC
                    for joint in JOINTS)
        return positions, fresh

    def publish_positions(self, roll, pitch):
        roll_limits = self.limits["roll_joint"]
        pitch_limits = self.limits["pitch_joint"]
        bounded_roll = clamp(float(roll), *roll_limits)
        bounded_pitch = clamp(float(pitch), *pitch_limits)
        self.publisher.publish(make_trajectory(bounded_roll, bounded_pitch))
        return bounded_roll, bounded_pitch


class GimbalKnobUI:
    """Tk UI; ROS callbacks run in a background executor thread."""

    def __init__(self, root, node, publish_rate):
        import tkinter as tk

        self.tk = tk
        self.root = root
        self.node = node
        self.publish_period_ms = max(10, round(1000.0 / publish_rate))
        self.active = False
        self.initialized_from_feedback = False
        self.publish_timer = None
        self.scales = {}
        self.feedback_labels = {}

        root.title("Gimbal live control")
        root.resizable(False, False)
        container = tk.Frame(root, padx=16, pady=14)
        container.grid(row=0, column=0, sticky="nsew")

        heading = tk.Label(
            container,
            text="Manual gimbal control",
            font=("TkDefaultFont", 14, "bold"),
        )
        heading.grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))

        for row, joint in zip((1, 3), JOINTS):
            lower, upper = node.limits[joint]
            label = tk.Label(container, text=joint.replace("_", " ").title())
            label.grid(row=row, column=0, sticky="w", padx=(0, 10))
            scale = tk.Scale(
                container,
                from_=lower,
                to=upper,
                resolution=0.005,
                orient=tk.HORIZONTAL,
                length=410,
                showvalue=False,
                command=lambda _value, name=joint: self._update_target_label(name),
            )
            scale.set(0.0)
            scale.grid(row=row, column=1, sticky="ew")
            value_label = tk.Label(container, width=23, anchor="e")
            value_label.grid(row=row, column=2, sticky="e", padx=(10, 0))
            self.scales[joint] = scale
            self.feedback_labels[joint] = value_label
            self._update_target_label(joint)

            bounds = tk.Label(
                container,
                text=f"Range {math.degrees(lower):.1f}° to {math.degrees(upper):.1f}°",
                fg="#555555",
            )
            bounds.grid(row=row + 1, column=1, sticky="w", pady=(0, 4))

        self.status = tk.StringVar(value="Waiting for fresh joint feedback…")
        status_label = tk.Label(container, textvariable=self.status, anchor="w")
        status_label.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(8, 8))

        buttons = tk.Frame(container)
        buttons.grid(row=6, column=0, columnspan=3, sticky="ew")
        self.start_button = tk.Button(
            buttons, text="Start live control", command=self.start_live, state=tk.DISABLED
        )
        self.start_button.pack(side=tk.LEFT)
        self.stop_button = tk.Button(
            buttons, text="Stop and hold", command=self.stop_and_hold, state=tk.DISABLED
        )
        self.stop_button.pack(side=tk.LEFT, padx=(8, 0))

        note = tk.Label(
            container,
            text=f"Both axes publish together at {publish_rate:g} Hz. Angles are radians internally.",
            fg="#555555",
        )
        note.grid(row=7, column=0, columnspan=3, sticky="w", pady=(10, 0))

        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.refresh)

    def _update_target_label(self, joint):
        value = float(self.scales[joint].get())
        self.feedback_labels[joint].configure(
            text=f"Target {value:+.3f} rad ({math.degrees(value):+.1f}°)"
        )

    def refresh(self):
        positions, feedback_fresh = self.node.feedback()
        if feedback_fresh and not self.initialized_from_feedback:
            for joint in JOINTS:
                lower, upper = self.node.limits[joint]
                self.scales[joint].set(clamp(positions[joint], lower, upper))
                self._update_target_label(joint)
            self.initialized_from_feedback = True

        for joint in JOINTS:
            if joint in positions:
                position = positions[joint]
                self.feedback_labels[joint].configure(
                    text=(f"Target {float(self.scales[joint].get()):+.3f} rad  |  "
                          f"Measured {position:+.3f} rad")
                )
            else:
                self._update_target_label(joint)

        subscribers = self.node.publisher.get_subscription_count()
        ready = feedback_fresh and subscribers > 0
        self.start_button.configure(
            state=(self.tk.DISABLED if self.active or not ready else self.tk.NORMAL)
        )
        self.stop_button.configure(state=(self.tk.NORMAL if self.active else self.tk.DISABLED))

        if self.active:
            if not feedback_fresh:
                self.active = False
                self.cancel_publish_timer()
                self.status.set("Feedback became stale; live publishing stopped.")
                self.stop_button.configure(state=self.tk.DISABLED)
            else:
                self.status.set(f"LIVE — publishing both axes at {1000 / self.publish_period_ms:.1f} Hz")
        elif not feedback_fresh:
            self.status.set(
                f"Waiting for fresh {self.node.joint_states_topic} feedback for both axes…"
            )
        elif subscribers == 0:
            self.status.set(
                f"Feedback ready; waiting for {self.node.controller_topic} subscriber…"
            )
        else:
            self.status.set("Ready — paused. Start live control when you want to move the gimbal.")

        self.root.after(50, self.refresh)

    def start_live(self):
        _positions, feedback_fresh = self.node.feedback()
        if not feedback_fresh or self.node.publisher.get_subscription_count() == 0:
            self.status.set("Cannot start: require fresh feedback and an active controller subscriber.")
            return
        self.active = True
        self.publish_current_targets()
        self.schedule_publish()

    def publish_current_targets(self):
        roll = self.scales["roll_joint"].get()
        pitch = self.scales["pitch_joint"].get()
        self.node.publish_positions(roll, pitch)

    def schedule_publish(self):
        if self.active:
            self.publish_timer = self.root.after(self.publish_period_ms, self.publish_tick)

    def cancel_publish_timer(self):
        if self.publish_timer is not None:
            self.root.after_cancel(self.publish_timer)
            self.publish_timer = None

    def publish_tick(self):
        self.publish_timer = None
        if not self.active:
            return
        _positions, feedback_fresh = self.node.feedback()
        if not feedback_fresh:
            self.active = False
            self.status.set("Feedback became stale; live publishing stopped.")
            return
        self.publish_current_targets()
        self.schedule_publish()

    def stop_and_hold(self):
        self.active = False
        self.cancel_publish_timer()
        positions, feedback_fresh = self.node.feedback()
        if feedback_fresh:
            for joint in JOINTS:
                lower, upper = self.node.limits[joint]
                self.scales[joint].set(clamp(positions[joint], lower, upper))
                self._update_target_label(joint)
            self.node.publish_positions(positions["roll_joint"], positions["pitch_joint"])
            self.status.set("Stopped; sent the latest measured position as the hold target.")
        else:
            self.status.set("Stopped publishing; feedback was stale, so no hold target was sent.")

    def close(self):
        if self.active:
            self.stop_and_hold()
        self.root.destroy()


def parse_args(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--controller-topic", default=DEFAULT_CONTROLLER_TOPIC,
        help=f"JointTrajectory topic (default: {DEFAULT_CONTROLLER_TOPIC}).",
    )
    parser.add_argument(
        "--joint-states-topic", default=DEFAULT_JOINT_STATES_TOPIC,
        help=f"JointState feedback topic (default: {DEFAULT_JOINT_STATES_TOPIC}).",
    )
    parser.add_argument(
        "--publish-rate", type=float, default=20.0,
        help="Live target publication rate in Hz (default: 20; valid range: 1–100).",
    )
    options, ros_args = parser.parse_known_args(args)
    if not math.isfinite(options.publish_rate) or not 1.0 <= options.publish_rate <= 100.0:
        parser.error("--publish-rate must be between 1 and 100 Hz")
    return options, ros_args


def main(args=None):
    options, ros_args = parse_args(args)
    limits = read_joint_limits()
    rclpy.init(args=ros_args)
    node = GimbalKnobNode(limits, options.controller_topic, options.joint_states_topic)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        import tkinter as tk

        root = tk.Tk()
        GimbalKnobUI(root, node, options.publish_rate)
        root.mainloop()
    except Exception as error:  # Report a useful message if no desktop is available.
        node.get_logger().error(f"Could not start the gimbal slider window: {error}")
        return 1
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
