#!/usr/bin/env python3

import csv
import os
from datetime import datetime

import cv2
import matplotlib.pyplot as plt
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node

from occupant_sensor_msgs.msg import OccupantSyncPacket


class DataRecorderNode(Node):

    def __init__(self):
        super().__init__('data_recorder_node')

        # ---------------------------------------------------------
        # ROS parameters
        # ---------------------------------------------------------
        self.declare_parameter(
            'output_root',
            os.path.expanduser('~/occupant_dataset')
        )

        self.declare_parameter(
            'max_samples',
            100
        )

        self.output_root = (
            self.get_parameter('output_root')
            .get_parameter_value()
            .string_value
        )

        self.max_samples = (
            self.get_parameter('max_samples')
            .get_parameter_value()
            .integer_value
        )

        # ---------------------------------------------------------
        # Create session folder
        # ---------------------------------------------------------
        session_time = datetime.now().strftime('%Y%m%d_%H%M%S')

        self.session_dir = os.path.join(
            self.output_root,
            f'session_{session_time}'
        )

        self.image_dir = os.path.join(
            self.session_dir,
            'images'
        )

        os.makedirs(
            self.image_dir,
            exist_ok=True
        )

        # ---------------------------------------------------------
        # CSV file
        # ---------------------------------------------------------
        self.csv_path = os.path.join(
            self.session_dir,
            'synchronized_data.csv'
        )

        self.csv_file = open(
            self.csv_path,
            mode='w',
            newline=''
        )

        self.csv_writer = csv.writer(
            self.csv_file
        )

        # CSV column names
        self.csv_writer.writerow([
            'sample_id',

            'packet_sec',
            'packet_nanosec',
            'packet_timestamp_ns',

            'image_sec',
            'image_nanosec',
            'image_timestamp_ns',

            'image_filename',

            'kg1',
            'kg2',
            'total_kg',
            'center_cm',

            'sync_delta'
        ])

        self.csv_file.flush()

        # ---------------------------------------------------------
        # Variables used later for graphs
        # ---------------------------------------------------------
        self.sample_numbers = []

        self.kg1_values = []
        self.kg2_values = []
        self.total_kg_values = []
        self.center_cm_values = []
        self.sync_delta_values = []

        # ---------------------------------------------------------
        # Image converter
        # ---------------------------------------------------------
        self.bridge = CvBridge()

        # ---------------------------------------------------------
        # Sample counter
        # ---------------------------------------------------------
        self.sample_count = 0

        self.recording_finished = False

        # ---------------------------------------------------------
        # Subscriber
        # ---------------------------------------------------------
        self.subscription = self.create_subscription(
            OccupantSyncPacket,
            '/occupant_sync_packet',
            self.sync_packet_callback,
            10
        )

        self.get_logger().info(
            'Data Recorder Node started.'
        )

        self.get_logger().info(
            f'Saving dataset to: {self.session_dir}'
        )

        self.get_logger().info(
            f'Maximum samples: {self.max_samples}'
        )

        self.get_logger().info(
            'Waiting for synchronized packets...'
        )

    # =============================================================
    # CALLBACK
    # =============================================================

    def sync_packet_callback(self, msg):

        # Do nothing after requested number of samples is collected
        if self.recording_finished:
            return

        try:

            # -----------------------------------------------------
            # Current sample number
            # -----------------------------------------------------
            self.sample_count += 1

            sample_id = self.sample_count

            # -----------------------------------------------------
            # Packet timestamp
            # -----------------------------------------------------
            packet_sec = msg.header.stamp.sec

            packet_nanosec = msg.header.stamp.nanosec

            packet_timestamp_ns = (
                packet_sec * 1_000_000_000
                + packet_nanosec
            )

            # -----------------------------------------------------
            # Original image timestamp
            # -----------------------------------------------------
            image_sec = msg.image.header.stamp.sec

            image_nanosec = msg.image.header.stamp.nanosec

            image_timestamp_ns = (
                image_sec * 1_000_000_000
                + image_nanosec
            )

            # -----------------------------------------------------
            # Create image filename
            # -----------------------------------------------------
            image_filename = (
                f'image_{sample_id:06d}_'
                f'{image_timestamp_ns}.jpg'
            )

            image_path = os.path.join(
                self.image_dir,
                image_filename
            )

            # -----------------------------------------------------
            # Convert ROS Image → OpenCV image
            # -----------------------------------------------------
            cv_image = self.bridge.imgmsg_to_cv2(
                msg.image,
                desired_encoding='bgr8'
            )

            # -----------------------------------------------------
            # Save image as JPEG
            # -----------------------------------------------------
            image_saved = cv2.imwrite(
                image_path,
                cv_image
            )

            if not image_saved:

                self.get_logger().error(
                    f'Failed to save image: {image_filename}'
                )

                return

            # -----------------------------------------------------
            # Read synchronized load-cell data
            # -----------------------------------------------------
            kg1 = float(msg.kg1)

            kg2 = float(msg.kg2)

            total_kg = float(msg.total_kg)

            center_cm = float(msg.center_cm)

            sync_delta = float(msg.sync_delta)

            # -----------------------------------------------------
            # Save one synchronized row to CSV
            # -----------------------------------------------------
            self.csv_writer.writerow([

                sample_id,

                packet_sec,
                packet_nanosec,
                packet_timestamp_ns,

                image_sec,
                image_nanosec,
                image_timestamp_ns,

                image_filename,

                kg1,
                kg2,
                total_kg,
                center_cm,

                sync_delta
            ])

            # Write immediately to disk
            self.csv_file.flush()

            # -----------------------------------------------------
            # Store values for graphs
            # -----------------------------------------------------
            self.sample_numbers.append(
                sample_id
            )

            self.kg1_values.append(
                kg1
            )

            self.kg2_values.append(
                kg2
            )

            self.total_kg_values.append(
                total_kg
            )

            self.center_cm_values.append(
                center_cm
            )

            self.sync_delta_values.append(
                sync_delta
            )

            # -----------------------------------------------------
            # Terminal output
            # -----------------------------------------------------
            self.get_logger().info(

                f'SAVED {sample_id}/{self.max_samples} | '
                f'kg1={kg1:.2f} | '
                f'kg2={kg2:.2f} | '
                f'total={total_kg:.2f} kg | '
                f'center={center_cm:.2f} cm | '
                f'Δt={sync_delta:.4f} s'

            )

            # -----------------------------------------------------
            # Stop after required samples
            # -----------------------------------------------------
            if self.sample_count >= self.max_samples:

                self.finish_recording()

        except Exception as error:

            self.get_logger().error(
                f'Error while saving sample: {error}'
            )

    # =============================================================
    # FINISH RECORDING
    # =============================================================

    def finish_recording(self):

        if self.recording_finished:
            return

        self.recording_finished = True

        self.get_logger().info(
            'Required number of samples collected.'
        )

        # Close CSV safely
        self.csv_file.flush()
        self.csv_file.close()

        # Generate graphs
        self.create_graphs()

        self.get_logger().info(
            '--------------------------------------------'
        )

        self.get_logger().info(
            'DATA COLLECTION COMPLETED'
        )

        self.get_logger().info(
            f'Samples collected: {self.sample_count}'
        )

        self.get_logger().info(
            f'Dataset saved at: {self.session_dir}'
        )

        self.get_logger().info(
            '--------------------------------------------'
        )

    # =============================================================
    # CREATE GRAPHS
    # =============================================================

    def create_graphs(self):

        try:

            # -----------------------------------------------------
            # Graph 1: Load-cell weight
            # -----------------------------------------------------
            plt.figure()

            plt.plot(
                self.sample_numbers,
                self.kg1_values,
                label='Load Cell 1'
            )

            plt.plot(
                self.sample_numbers,
                self.kg2_values,
                label='Load Cell 2'
            )

            plt.plot(
                self.sample_numbers,
                self.total_kg_values,
                label='Total Weight'
            )

            plt.xlabel(
                'Sample Number'
            )

            plt.ylabel(
                'Weight (kg)'
            )

            plt.title(
                'Load Cell Data'
            )

            plt.legend()

            plt.grid(True)

            plt.tight_layout()

            plt.savefig(
                os.path.join(
                    self.session_dir,
                    'loadcell_weight_graph.png'
                )
            )

            plt.close()

            # -----------------------------------------------------
            # Graph 2: Center position
            # -----------------------------------------------------
            plt.figure()

            plt.plot(
                self.sample_numbers,
                self.center_cm_values
            )

            plt.xlabel(
                'Sample Number'
            )

            plt.ylabel(
                'Center Position (cm)'
            )

            plt.title(
                'Occupant Center Position'
            )

            plt.grid(True)

            plt.tight_layout()

            plt.savefig(
                os.path.join(
                    self.session_dir,
                    'center_position_graph.png'
                )
            )

            plt.close()

            # -----------------------------------------------------
            # Graph 3: Synchronization delta
            # -----------------------------------------------------
            plt.figure()

            plt.plot(
                self.sample_numbers,
                self.sync_delta_values
            )

            plt.xlabel(
                'Sample Number'
            )

            plt.ylabel(
                'Synchronization Delta (seconds)'
            )

            plt.title(
                'Camera - Load Cell Synchronization'
            )

            plt.grid(True)

            plt.tight_layout()

            plt.savefig(
                os.path.join(
                    self.session_dir,
                    'sync_delta_graph.png'
                )
            )

            plt.close()

            self.get_logger().info(
                'Graphs created successfully.'
            )

        except Exception as error:

            self.get_logger().error(
                f'Error creating graphs: {error}'
            )

    # =============================================================
    # CLEAN SHUTDOWN
    # =============================================================

    def destroy_node(self):

        if (
            hasattr(self, 'csv_file')
            and not self.csv_file.closed
        ):

            self.csv_file.flush()
            self.csv_file.close()

        super().destroy_node()


# =============================================================
# MAIN
# =============================================================

def main(args=None):

    rclpy.init(args=args)

    node = DataRecorderNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().info(
            'Recording stopped manually.'
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':

    main()
