#!/usr/bin/env python3

import os
import json
import time
import statistics
import warnings
from collections import deque

import rclpy
from rclpy.node import Node

from std_msgs.msg import Header
from occupant_sensor_msgs.msg import LoadCellStamped

from hx711 import HX711
import RPi.GPIO as GPIO


warnings.filterwarnings("ignore")
GPIO.setwarnings(False)


# GPIO pins from load-cell team code
LC1_DT, LC1_SCK = 5, 6       # LEFT load cell
LC2_DT, LC2_SCK = 23, 24     # RIGHT load cell

# Filter parameters from load-cell team code
DESPIKE_WINDOW = 9
SENSITIVITY = 3.0
SMOOTH_WINDOW = 5

# Seat/load-cell geometry
TOTAL_DISTANCE_CM = 41
CENTER_THRESHOLD_CM = 5

# Calibration
CAL_SAMPLES = 30



def median(values):
    s = sorted(values)
    n = len(s)
    mid = n // 2
    return s[mid] if n % 2 else (s[mid - 1] + s[mid]) / 2


class SlidingFilter:
    """
    Sliding despike + smoothing filter.

    Step 1:
        Use median + MAD to detect spikes.

    Step 2:
        Replace outlier with median.

    Step 3:
        Smooth using moving average.
    """

    def __init__(self, despike_window=DESPIKE_WINDOW, k=SENSITIVITY, smooth_window=SMOOTH_WINDOW):
        self.k = k
        self.raw_buffer = deque(maxlen=despike_window)
        self.smooth_buffer = deque(maxlen=smooth_window)

    def update(self, raw_value):
        self.raw_buffer.append(raw_value)

        window = list(self.raw_buffer)
        med = median(window)
        mad = median([abs(v - med) for v in window])

        threshold = self.k * 1.4826 * mad

        # If MAD is zero during stable readings, avoid falsely detecting everything as outlier
        if threshold == 0:
            is_outlier = False
        else:
            is_outlier = abs(raw_value - med) > threshold

        despiked_value = med if is_outlier else raw_value

        self.smooth_buffer.append(despiked_value)
        smoothed_value = sum(self.smooth_buffer) / len(self.smooth_buffer)

        return smoothed_value, is_outlier

    def reset(self):
        self.raw_buffer.clear()
        self.smooth_buffer.clear()


def get_stable_median(hx, samples=CAL_SAMPLES):
    """
    Collect stable HX711 readings and return median after IQR outlier removal.
    """
    readings = []

    print(f"  Collecting {samples} samples", end="", flush=True)

    for i in range(samples):
        try:
            val = hx.get_raw_data(2)[0]

            # Invalid HX711 values ignored
            if val not in (8388607, -8388608, 0):
                readings.append(val)

        except Exception:
            pass

        time.sleep(0.1)

        if i % 10 == 0:
            print(".", end="", flush=True)

    print(" done")

    if not readings:
        raise RuntimeError("No valid HX711 readings collected during calibration")

    if len(readings) < 5:
        return statistics.median(readings)

    sorted_r = sorted(readings)
    n = len(sorted_r)

    q25 = sorted_r[int(n * 0.25)]
    q75 = sorted_r[int(n * 0.75)]
    iqr = q75 - q25

    if iqr == 0:
        return statistics.median(readings)

    filtered = [
        v for v in readings
        if (q25 - 3 * iqr) <= v <= (q75 + 3 * iqr)
    ]

    if not filtered:
        filtered = readings

    return statistics.median(filtered)


def get_position(left_kg, right_kg):
    """
    Calculate occupant/load center position from left and right load-cell values.

    Output offset:
        Negative = left side
        Positive = right side
    """
    total = left_kg + right_kg

    if total <= 0:
        return "CENTERED", 0.0

    offset_cm = (TOTAL_DISTANCE_CM / 2.0) * (right_kg - left_kg) / total

    if abs(offset_cm) <= CENTER_THRESHOLD_CM:
        return "CENTERED", offset_cm

    side = "RIGHT" if offset_cm > 0 else "LEFT"
    return side, offset_cm


class LiveHx711LoadcellPublisher(Node):
    def __init__(self):
        super().__init__("live_hx711_loadcell_publisher")

        self.declare_parameter(
            "calibration_file",
            os.path.expanduser(
                "~/.ros/occupant_sensor_pipeline/loadcell_calibration.json"
            ),
        )

        self.calibration_file = (
            self.get_parameter("calibration_file")
            .get_parameter_value()
            .string_value
        )

        self.publisher_ = self.create_publisher(
            LoadCellStamped,
            "/loadcell_stamped",
            10
        )

        self.get_logger().info("Initializing HX711 load cells...")

        self.hx_left = HX711(LC1_DT, LC1_SCK)
        self.hx_right = HX711(LC2_DT, LC2_SCK)

        self.hx_left.reset()
        self.hx_right.reset()

        time.sleep(2)

        self.filter_left = SlidingFilter()
        self.filter_right = SlidingFilter()

        self.baseline_left = None
        self.baseline_right = None
        self.scale_factor_left = None
        self.scale_factor_right = None

        self.load_or_run_calibration()

        self.filter_left.reset()
        self.filter_right.reset()

        # 0.1 s = 10 Hz, same as previous CSV publisher timing
        self.timer = self.create_timer(0.1, self.publish_loadcell)

        self.get_logger().info("Live HX711 load-cell publisher started")
        self.get_logger().info("Publishing /loadcell_stamped")
        self.get_logger().info("Message format: [left_kg, right_kg, total_kg, center_cm]")

    def load_or_run_calibration(self):
        """
        Load calibration if file exists.
        Otherwise run interactive calibration and save calibration.
        """
        if os.path.isfile(self.calibration_file):
            with open(self.calibration_file, "r") as f:
                data = json.load(f)

            self.baseline_left = float(data["baseline_left"])
            self.baseline_right = float(data["baseline_right"])
            self.scale_factor_left = float(data["scale_factor_left"])
            self.scale_factor_right = float(data["scale_factor_right"])

            self.get_logger().info(
                f"Loaded calibration from {self.calibration_file}"
            )
            self.get_logger().info(
                f"LEFT baseline={self.baseline_left:.0f}, factor={self.scale_factor_left:.4f}"
            )
            self.get_logger().info(
                f"RIGHT baseline={self.baseline_right:.0f}, factor={self.scale_factor_right:.4f}"
            )
            return

        self.run_interactive_calibration()

    def run_interactive_calibration(self):
        """
        First-time calibration:
            1. Empty both load cells
            2. Known weight on left
            3. Same or known weight on right
        """
        print("\n" + "=" * 60)
        print("LOAD CELL CALIBRATION")
        print("=" * 60)

        print("\nSTEP 1: Make sure BOTH load cells are EMPTY")
        input("Press ENTER when both are empty...")

        print("\nGetting LEFT baseline...")
        self.baseline_left = get_stable_median(self.hx_left)
        print(f"Baseline LEFT:  {self.baseline_left:.0f}")

        print("\nGetting RIGHT baseline...")
        self.baseline_right = get_stable_median(self.hx_right)
        print(f"Baseline RIGHT: {self.baseline_right:.0f}")

        print("\n" + "=" * 60)
        print("STEP 2: Place known weight on LEFT load cell")
        print("=" * 60)
        input("Press ENTER when weight is placed and stable...")

        weighted_left = get_stable_median(self.hx_left)
        known_kg_left = float(input("Enter weight in KG for LEFT calibration: "))

        if known_kg_left <= 0:
            raise RuntimeError("Known weight must be greater than zero")

        self.scale_factor_left = (weighted_left - self.baseline_left) / known_kg_left

        print(f"LEFT weighted raw: {weighted_left:.0f}")
        print(f"LEFT scale factor: {self.scale_factor_left:.4f}")

        print("\n" + "=" * 60)
        print("STEP 3: Move same/known weight to RIGHT load cell")
        print("=" * 60)
        input("Press ENTER when weight is placed and stable...")

        weighted_right = get_stable_median(self.hx_right)
        known_kg_right = float(input("Enter weight in KG for RIGHT calibration: "))

        if known_kg_right <= 0:
            raise RuntimeError("Known weight must be greater than zero")

        self.scale_factor_right = (weighted_right - self.baseline_right) / known_kg_right

        print(f"RIGHT weighted raw: {weighted_right:.0f}")
        print(f"RIGHT scale factor: {self.scale_factor_right:.4f}")

        data = {
            "baseline_left": self.baseline_left,
            "baseline_right": self.baseline_right,
            "scale_factor_left": self.scale_factor_left,
            "scale_factor_right": self.scale_factor_right,
            "lc1_dt": LC1_DT,
            "lc1_sck": LC1_SCK,
            "lc2_dt": LC2_DT,
            "lc2_sck": LC2_SCK,
            "total_distance_cm": TOTAL_DISTANCE_CM,
            "created_time": time.strftime("%Y-%m-%d %H:%M:%S")
        }

        calibration_directory = os.path.dirname(
            self.calibration_file
        )

        if calibration_directory:
            os.makedirs(
                calibration_directory,
                exist_ok=True
            )

        with open(self.calibration_file, "w") as f:
            json.dump(data, f, indent=2)

        print("\n" + "=" * 60)
        print("CALIBRATION COMPLETE")
        print(
            f"Saved calibration to: {self.calibration_file}"
        )
        print(f"LEFT  baseline={self.baseline_left:.0f}, factor={self.scale_factor_left:.4f}")
        print(f"RIGHT baseline={self.baseline_right:.0f}, factor={self.scale_factor_right:.4f}")
        print("=" * 60 + "\n")

    def read_raw_values(self):
        raw_left = self.hx_left.get_raw_data(2)[0]
        raw_right = self.hx_right.get_raw_data(2)[0]

        return raw_left, raw_right

    def publish_loadcell(self):
        try:
            raw_left, raw_right = self.read_raw_values()

            # Ignore invalid HX711 values
            if raw_left in (8388607, -8388608, 0):
                self.get_logger().warn(f"Invalid LEFT HX711 raw value: {raw_left}")
                return

            if raw_right in (8388607, -8388608, 0):
                self.get_logger().warn(f"Invalid RIGHT HX711 raw value: {raw_right}")
                return

            filtered_left, outlier_left = self.filter_left.update(raw_left)
            filtered_right, outlier_right = self.filter_right.update(raw_right)

            kg_left = (filtered_left - self.baseline_left) / self.scale_factor_left
            kg_right = (filtered_right - self.baseline_right) / self.scale_factor_right

            # Avoid tiny negative noise around zero
            if abs(kg_left) < 0.05:
                kg_left = 0.0
            if abs(kg_right) < 0.05:
                kg_right = 0.0

            total_kg = kg_left + kg_right
            side, center_cm = get_position(kg_left, kg_right)

            now_ns = time.time_ns()

            msg = LoadCellStamped()
            msg.header = Header()
            msg.header.stamp.sec = int(now_ns // 1_000_000_000)
            msg.header.stamp.nanosec = int(now_ns % 1_000_000_000)
            msg.header.frame_id = "seat_loadcell_frame"

            # Your current LoadCellStamped.msg is: float32[4] loadcells
            # Format: [left_kg, right_kg, total_kg, center_cm]
            msg.loadcells = [
                float(kg_left),
                float(kg_right),
                float(total_kg),
                float(center_cm),
            ]

            self.publisher_.publish(msg)

            if outlier_left or outlier_right:
                self.get_logger().warn(
                    f"Outlier removed | left={outlier_left}, right={outlier_right}"
                )

            self.get_logger().info(
                f"LOADCELL | L={kg_left:.3f} kg | R={kg_right:.3f} kg | "
                f"Total={total_kg:.3f} kg | Center={center_cm:+.2f} cm | {side}"
            )

        except Exception as e:
            self.get_logger().error(f"Load-cell publish error: {e}")

    def destroy_node(self):
        try:
            GPIO.cleanup()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = LiveHx711LoadcellPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
