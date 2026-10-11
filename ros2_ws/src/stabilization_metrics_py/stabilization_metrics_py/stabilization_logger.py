"""Writes the jitter metrics of turbulence_stabilization_node to CSV.

The C++ node publishes roll_jitter_rad and translation_jitter_px for every
frame; this small Python node only writes both to disk with a timestamp.
Use it to compare stabilization quality at different wind speeds (see
docs/optimization_plan.md "Test plan"). It is not on the
performance-critical path, so Python was chosen.
"""

import csv
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


class StabilizationLogger(Node):
    def __init__(self) -> None:
        super().__init__("stabilization_logger")

        self.declare_parameter(
            "roll_jitter_topic", "/turbulence_stabilization_node/roll_jitter_rad"
        )
        self.declare_parameter(
            "translation_jitter_topic",
            "/turbulence_stabilization_node/translation_jitter_px",
        )
        self.declare_parameter(
            "output_csv",
            os.path.expanduser("~/turbulence_stabilization_jitter_log.csv"),
        )

        roll_topic = (
            self.get_parameter("roll_jitter_topic").get_parameter_value().string_value
        )
        translation_topic = (
            self.get_parameter("translation_jitter_topic")
            .get_parameter_value()
            .string_value
        )
        self._output_csv = (
            self.get_parameter("output_csv").get_parameter_value().string_value
        )

        self._csv_file = open(self._output_csv, "w", newline="")
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow(["wall_time", "metric", "value"])

        self._roll_sub = self.create_subscription(
            Float64, roll_topic, lambda msg: self._on_metric("roll_jitter_rad", msg), 10
        )
        self._translation_sub = self.create_subscription(
            Float64,
            translation_topic,
            lambda msg: self._on_metric("translation_jitter_px", msg),
            10,
        )
        # Flush once per second instead of after every row (about 40 rows/s).
        self._flush_timer = self.create_timer(1.0, self._csv_file.flush)
        self.get_logger().info(f"stabilization_logger started, output: {self._output_csv}")

    def _on_metric(self, name: str, msg: Float64) -> None:
        self._writer.writerow([time.time(), name, msg.data])

    def destroy_node(self) -> bool:
        self._csv_file.close()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = StabilizationLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
