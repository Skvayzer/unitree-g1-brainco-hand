#!/usr/bin/env python3
"""Read-only terminal dashboard for BrainCo Revo2 tactile feedback."""

import argparse
import curses
import math
import time

import rclpy
from rclpy.node import Node
from ros2_stark_msgs.msg import TouchStatus


FINGER_NAMES = ("Thumb", "Index", "Middle", "Ring", "Pinky")
SIDES = ("left", "right")
TOPICS = {
    "left": "/left_hand/touch_status_126",
    "right": "/right_hand/touch_status_127",
}
STATUS_FLAGS = (
    (0x01, "RAW INVALID"),
    (0x02, "STALE"),
    (0x04, "TIMEOUT"),
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Visualize BrainCo Revo2 tactile data without sending commands."
    )
    parser.add_argument(
        "--hand",
        choices=("both", "left", "right"),
        default="both",
        help="hand(s) shown initially (default: both)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=15.0,
        help="screen refresh rate in Hz (default: 15)",
    )
    parser.add_argument(
        "--stale-after",
        type=float,
        default=1.0,
        help="mark feedback stale after this many seconds (default: 1.0)",
    )
    parser.add_argument(
        "--fixed-scale",
        action="store_true",
        help="use fixed maxima instead of automatically adapting bars",
    )
    parser.add_argument("--normal-max", type=float, default=1000.0)
    parser.add_argument("--tangential-max", type=float, default=1000.0)
    parser.add_argument("--proximity-max", type=float, default=20000.0)
    return parser.parse_args()


class TactileMonitorNode(Node):
    """Subscriber-only node. This class deliberately creates no publishers."""

    def __init__(self):
        super().__init__("brainco_tactile_monitor")
        self.frames = {side: None for side in SIDES}
        self.received_at = {side: None for side in SIDES}
        self._subscriptions = []

        for side in SIDES:
            subscription = self.create_subscription(
                TouchStatus,
                TOPICS[side],
                lambda msg, selected_side=side: self._receive(selected_side, msg),
                10,
            )
            self._subscriptions.append(subscription)

    def _receive(self, side, msg):
        self.frames[side] = msg
        self.received_at[side] = time.monotonic()


class Dashboard:
    METRICS = (
        ("N", "normal", curses.COLOR_GREEN),
        ("T", "tangential", curses.COLOR_YELLOW),
        ("P", "proximity", curses.COLOR_CYAN),
    )

    def __init__(self, screen, node, args):
        self.screen = screen
        self.node = node
        self.args = args
        self.hand_mode = args.hand
        self.detail = False
        self.baseline = {}
        self.peaks = {}
        self.last_render = time.monotonic()

        curses.curs_set(0)
        screen.nodelay(True)
        screen.keypad(True)
        if curses.has_colors():
            curses.start_color()
            curses.use_default_colors()
            curses.init_pair(1, curses.COLOR_GREEN, -1)
            curses.init_pair(2, curses.COLOR_YELLOW, -1)
            curses.init_pair(3, curses.COLOR_CYAN, -1)
            curses.init_pair(4, curses.COLOR_RED, -1)
            curses.init_pair(5, curses.COLOR_WHITE, -1)

    @staticmethod
    def _channels(item):
        return {
            "normal": (
                item.normal_force1,
                item.normal_force2,
                item.normal_force3,
            ),
            "tangential": (
                item.tangential_force1,
                item.tangential_force2,
                item.tangential_force3,
            ),
            "direction": (
                item.tangential_direction1,
                item.tangential_direction2,
                item.tangential_direction3,
            ),
            "proximity": (
                item.self_proximity1,
                item.self_proximity2,
                item.mutual_proximity,
            ),
        }

    def _adjusted(self, side, finger_index, metric, values):
        key = (side, finger_index, metric)
        base = self.baseline.get(key, (0, 0, 0))
        return tuple(abs(float(value) - float(origin)) for value, origin in zip(values, base))

    def _scale(self, side, finger_index, metric, value):
        fixed = {
            "normal": self.args.normal_max,
            "tangential": self.args.tangential_max,
            "proximity": self.args.proximity_max,
        }[metric]
        if self.args.fixed_scale:
            return max(1.0, fixed)

        key = (side, finger_index, metric)
        old_peak = self.peaks.get(key, 1.0)
        peak = max(float(value), old_peak * 0.997)
        self.peaks[key] = peak
        return max(1.0, peak * 1.15)

    @staticmethod
    def _bar(value, maximum, width):
        ratio = 0.0 if maximum <= 0 else min(1.0, max(0.0, value / maximum))
        filled = int(round(ratio * width))
        return "█" * filled + "·" * (width - filled)

    @staticmethod
    def _touch_status(status):
        """Decode the protocol's high-byte sequence and low-byte flags."""
        sequence = (int(status) >> 8) & 0xFF
        flags = int(status) & 0xFF
        if flags == 0:
            return "OK seq={}".format(sequence), True

        labels = [name for mask, name in STATUS_FLAGS if flags & mask]
        known_mask = sum(mask for mask, _ in STATUS_FLAGS)
        unknown = flags & ~known_mask
        if unknown:
            labels.append("FLAGS=0x{:02X}".format(unknown))
        return "{} seq={}".format("|".join(labels), sequence), False

    def _color(self, number):
        return curses.color_pair(number) if curses.has_colors() else 0

    def _put(self, row, col, text, style=0):
        height, width = self.screen.getmaxyx()
        if row < 0 or row >= height or col >= width:
            return
        try:
            self.screen.addnstr(row, col, text, max(0, width - col - 1), style)
        except curses.error:
            pass

    def _capture_baseline(self):
        for side in SIDES:
            frame = self.node.frames[side]
            if frame is None:
                continue
            for finger_index, item in enumerate(frame.data):
                channels = self._channels(item)
                for metric in ("normal", "tangential", "proximity"):
                    self.baseline[(side, finger_index, metric)] = channels[metric]
        self.peaks.clear()

    def _visible_sides(self):
        return SIDES if self.hand_mode == "both" else (self.hand_mode,)

    def _cycle_hand(self):
        modes = ("both", "left", "right")
        self.hand_mode = modes[(modes.index(self.hand_mode) + 1) % len(modes)]

    def _draw_hand(self, row, side, bar_width):
        frame = self.node.frames[side]
        received_at = self.node.received_at[side]
        if frame is None or received_at is None:
            self._put(row, 0, "{} hand: waiting for {}".format(side.upper(), TOPICS[side]), self._color(4))
            return row + 2

        age = time.monotonic() - received_at
        stale = age > self.args.stale_after
        heading_style = self._color(4 if stale else 5) | curses.A_BOLD
        state_text = "STALE" if stale else "LIVE"
        self._put(
            row,
            0,
            "{} HAND  slave={}  {}  age={:.2f}s".format(
                side.upper(), frame.slave_id, state_text, age
            ),
            heading_style,
        )
        row += 1

        for finger_index, item in enumerate(frame.data):
            channels = self._channels(item)
            metric_details = []
            col = 0
            finger_label = "{:<7}".format(FINGER_NAMES[finger_index])
            self._put(row, col, finger_label, curses.A_BOLD)
            col += len(finger_label) + 1

            for color_pair, (label, metric, _) in enumerate(self.METRICS, start=1):
                adjusted = self._adjusted(
                    side, finger_index, metric, channels[metric]
                )
                value = max(adjusted)
                maximum = self._scale(side, finger_index, metric, value)
                displayed_value = (
                    "{:>6.2f}N".format(value * 0.01)
                    if metric in ("normal", "tangential")
                    else "{:>7.0f}".format(value)
                )
                metric_text = "{} [{}] {}".format(
                    label, self._bar(value, maximum, bar_width), displayed_value
                )
                self._put(row, col, metric_text, self._color(color_pair))
                col += len(metric_text) + 1
                metric_details.append(
                    "{}={}".format(label, "/".join(str(int(v)) for v in channels[metric]))
                )

            status_name, status_ok = self._touch_status(item.status)
            status_style = self._color(5) if status_ok else self._color(4)
            self._put(row, col, "status={}".format(status_name), status_style)
            row += 1

            if self.detail:
                detail = "         {}  DIR={}".format(
                    "  ".join(metric_details),
                    "/".join(str(int(v)) for v in channels["direction"]),
                )
                self._put(row, 0, detail, curses.A_DIM)
                row += 1

        return row + 1

    def draw(self):
        self.screen.erase()
        height, width = self.screen.getmaxyx()
        side_count = len(self._visible_sides())
        detail_lines = 5 if self.detail else 0
        needed_height = 4 + side_count * (7 + detail_lines)

        title = "BrainCo Revo2 Tactile Monitor  [READ ONLY]"
        self._put(0, 0, title, curses.A_BOLD)
        scale_mode = "fixed" if self.args.fixed_scale else "auto"
        self._put(
            1,
            0,
            "N=normal force   T=tangential force   P=proximity   scale={}".format(scale_mode),
        )
        self._put(2, 0, "Bars show the strongest of the three channels; press d for raw channels.", curses.A_DIM)

        # Fit three metric bars and numeric values into the available width.
        bar_width = max(3, min(18, (width - 64) // 3))
        row = 4
        for side in self._visible_sides():
            row = self._draw_hand(row, side, bar_width)

        footer = "q quit   h hand view   d details   b capture unloaded baseline   r reset scale"
        self._put(height - 1, 0, footer, curses.A_REVERSE)
        if height < needed_height:
            self._put(
                height - 2,
                0,
                "Terminal is too short for every row; enlarge it or press h to show one hand.",
                self._color(4),
            )
        self.screen.refresh()

    def handle_key(self):
        try:
            key = self.screen.getch()
        except curses.error:
            return True
        if key in (ord("q"), ord("Q")):
            return False
        if key in (ord("h"), ord("H")):
            self._cycle_hand()
        elif key in (ord("d"), ord("D")):
            self.detail = not self.detail
        elif key in (ord("b"), ord("B")):
            self._capture_baseline()
        elif key in (ord("r"), ord("R")):
            self.peaks.clear()
        return True

    def run(self):
        period = 1.0 / max(1.0, self.args.rate)
        running = True
        while running and rclpy.ok():
            started = time.monotonic()
            rclpy.spin_once(self.node, timeout_sec=0.0)
            running = self.handle_key()
            self.draw()
            remaining = period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)


def main():
    args = parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        raise SystemExit("--rate must be a positive finite number")

    rclpy.init()
    node = TactileMonitorNode()
    try:
        curses.wrapper(lambda screen: Dashboard(screen, node, args).run())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
