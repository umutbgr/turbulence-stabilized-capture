"""ruzgar_stabilizasyon_node'un jitter metriklerini CSV'ye kaydeder.

C++ node'u her karede roll_jitter_rad ve translation_jitter_px'i
yayinlar; bu kucuk Python node'u sadece ikisini zaman damgasiyla diske
yazar. Farkli ruzgar hizlarinda stabilizasyon kalitesini karsilastirmak
icin kullanilir (bkz. docs/optimizasyon_plani.md "Test plani").
Performans kritik yolda degil, bu yuzden Python tercih edildi.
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
            "roll_jitter_topic", "/ruzgar_stabilizasyon_node/roll_jitter_rad"
        )
        self.declare_parameter(
            "translation_jitter_topic",
            "/ruzgar_stabilizasyon_node/translation_jitter_px",
        )
        self.declare_parameter(
            "output_csv",
            os.path.expanduser("~/ruzgar_stabilizasyon_jitter_log.csv"),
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
        self.get_logger().info(f"stabilization_logger baslatildi, cikis: {self._output_csv}")

    def _on_metric(self, name: str, msg: Float64) -> None:
        self._writer.writerow([time.time(), name, msg.data])
        self._csv_file.flush()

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
