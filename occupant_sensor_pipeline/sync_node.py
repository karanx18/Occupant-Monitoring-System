import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from occupant_sensor_msgs.msg import LoadCellStamped
from occupant_sensor_msgs.msg import OccupantSyncPacket
from message_filters import Subscriber, ApproximateTimeSynchronizer


class SyncNode(Node):
    def __init__(self):
        super().__init__("sync_node")

        self.declare_parameter("queue_size", 20)
        self.declare_parameter("sync_slop", 0.10)

        queue_size = (
            self.get_parameter("queue_size")
            .get_parameter_value()
            .integer_value
        )

        sync_slop = (
            self.get_parameter("sync_slop")
            .get_parameter_value()
            .double_value
        )
        self.sync_publisher = self.create_publisher(
            OccupantSyncPacket,
            "/occupant_sync_packet",
            10
        )

        self.loadcell_sub = Subscriber(self, LoadCellStamped, "/loadcell_stamped")
        self.camera_sub = Subscriber(self, Image, "/camera/image_raw")

        self.sync = ApproximateTimeSynchronizer(
            [self.loadcell_sub, self.camera_sub],
            queue_size=queue_size,
            slop=sync_slop
        )

        self.sync.registerCallback(self.sync_callback)

        self.get_logger().info("Synchronization node started.")
        self.get_logger().info(f"Queue size: {queue_size}")
        self.get_logger().info(f"Synchronization slop: {sync_slop:.3f} seconds")
        self.get_logger().info("Publishing /occupant_sync_packet")

    def sync_callback(self, loadcell_msg, image_msg):
        load_time = loadcell_msg.header.stamp.sec + loadcell_msg.header.stamp.nanosec * 1e-9
        image_time = image_msg.header.stamp.sec + image_msg.header.stamp.nanosec * 1e-9

        time_difference = abs(load_time - image_time)

        sync_msg = OccupantSyncPacket()
        sync_msg.header.stamp = self.get_clock().now().to_msg()
        sync_msg.header.frame_id = "occupant_sync_frame"

        sync_msg.kg1 = float(loadcell_msg.loadcells[0])
        sync_msg.kg2 = float(loadcell_msg.loadcells[1])
        sync_msg.total_kg = float(loadcell_msg.loadcells[2])
        sync_msg.center_cm = float(loadcell_msg.loadcells[3])
        sync_msg.sync_delta = float(time_difference)

        sync_msg.image = image_msg

        self.sync_publisher.publish(sync_msg)

        self.get_logger().info(
            f"PUBLISHED /occupant_sync_packet | Δt={time_difference:.4f}s | "
            f"LC=[kg1={sync_msg.kg1:.2f}, kg2={sync_msg.kg2:.2f}, "
            f"total_kg={sync_msg.total_kg:.2f}, center_cm={sync_msg.center_cm:.2f}] | "
            f"Image={sync_msg.image.width}x{sync_msg.image.height}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = SyncNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
