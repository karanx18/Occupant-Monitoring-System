#!/usr/bin/env python3

import csv
import os
import re
import threading
from datetime import datetime

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node

from occupant_sensor_msgs.msg import OccupantSyncPacket


# -----------------------------------------------------------------------------
# DATA COLLECTION PLAN
# target_samples = number of synchronized packets captured after one ENTER press
# -----------------------------------------------------------------------------
COLLECTION_PLAN = [
    {
        'category': 'Specific Position',
        'folder': 'specific_positions',
        'scenarios': [
            ('Seated Upright', 1),
            ('Seated Forward', 1),
            ('Seated Left', 1),
            ('Seated Right', 1),
        ],
    },
    {
        'category': 'Dynamic Dataset',
        'folder': 'dynamic_dataset',
        'scenarios': [
            ('Shift Weight', 30),
            ('Dashboard', 30),
            ('Glovebox', 30),
            ('Backseat', 30),
            ('Sideways', 30),
            ('Slouch', 30),
        ],
    },
    {
        'category': 'Occlusion Scenarios',
        'folder': 'occlusion_scenarios',
        'scenarios': [
            ('Cap Glasses', 1),
            ('Crossed Arms', 1),
            ('Backpack on Front', 1),
            ('Seat Belt', 1),
        ],
    },
    {
        'category': 'Lighting Variation',
        'folder': 'lighting_variation',
        'scenarios': [
            ('Daylight', 1),
            ('Dusk', 1),
            ('Darkness', 1),
            ('Glare', 1),
        ],
    },
]


def safe_folder_name(text):
    """Convert a scenario name to a filesystem-friendly folder name."""
    return re.sub(r'[^a-z0-9]+', '_', text.lower()).strip('_')


class SpecialDataRecorderNode(Node):

    def __init__(self):
        super().__init__('special_data_recorder_node')

        # ------------------------------------------------------------------
        # ROS parameter
        # ------------------------------------------------------------------
        self.declare_parameter(
            'output_root',
            os.path.expanduser('~/occupant_special_dataset')
        )

        self.output_root = (
            self.get_parameter('output_root')
            .get_parameter_value()
            .string_value
        )

        # ------------------------------------------------------------------
        # Create one session folder
        # ------------------------------------------------------------------
        session_time = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.session_dir = os.path.join(
            self.output_root,
            f'session_{session_time}'
        )
        os.makedirs(self.session_dir, exist_ok=True)

        # ------------------------------------------------------------------
        # ROS image converter
        # ------------------------------------------------------------------
        self.bridge = CvBridge()

        # ------------------------------------------------------------------
        # Thread-safe recording state
        # ------------------------------------------------------------------
        self.state_lock = threading.Lock()
        self.capture_complete = threading.Event()

        self.active_capture = False
        self.current_category = None
        self.current_category_folder = None
        self.current_scenario = None
        self.current_scenario_folder = None
        self.current_target_samples = 0
        self.current_scenario_count = 0

        self.global_sample_count = 0
        self.collection_finished = False
        self.files_finalized = False

        # ------------------------------------------------------------------
        # Per-category CSV files and graph data
        # ------------------------------------------------------------------
        self.category_resources = {}
        self.prepare_category_storage()

        # ------------------------------------------------------------------
        # Subscriber
        # ------------------------------------------------------------------
        self.subscription = self.create_subscription(
            OccupantSyncPacket,
            '/occupant_sync_packet',
            self.sync_packet_callback,
            10
        )

        self.get_logger().info('Special Data Recorder Node started.')
        self.get_logger().info(f'Dataset session: {self.session_dir}')
        self.get_logger().info('Waiting for /occupant_sync_packet...')
        self.get_logger().info('Recording starts only when ENTER is pressed.')

        # Prompting must not block the ROS 2 callback thread.
        self.prompt_thread = threading.Thread(
            target=self.collection_prompt_loop,
            daemon=True
        )
        self.prompt_thread.start()

    # =========================================================================
    # STORAGE SETUP
    # =========================================================================

    def prepare_category_storage(self):
        for category_info in COLLECTION_PLAN:
            category = category_info['category']
            category_folder_name = category_info['folder']

            category_dir = os.path.join(
                self.session_dir,
                category_folder_name
            )
            images_root = os.path.join(category_dir, 'images')
            graphs_dir = os.path.join(category_dir, 'graphs')

            os.makedirs(images_root, exist_ok=True)
            os.makedirs(graphs_dir, exist_ok=True)

            # Create one image subfolder for every scenario.
            scenario_dirs = {}
            for scenario_name, _ in category_info['scenarios']:
                scenario_folder = safe_folder_name(scenario_name)
                scenario_dir = os.path.join(images_root, scenario_folder)
                os.makedirs(scenario_dir, exist_ok=True)
                scenario_dirs[scenario_name] = scenario_dir

            csv_path = os.path.join(
                category_dir,
                'synchronized_data.csv'
            )

            csv_file = open(csv_path, mode='w', newline='')
            csv_writer = csv.writer(csv_file)

            csv_writer.writerow([
                'global_sample_id',
                'category',
                'scenario',
                'scenario_sample_id',

                'packet_sec',
                'packet_nanosec',
                'packet_timestamp_ns',

                'image_sec',
                'image_nanosec',
                'image_timestamp_ns',

                'image_filename',
                'image_relative_path',

                'kg1',
                'kg2',
                'total_kg',
                'center_cm',
                'sync_delta'
            ])
            csv_file.flush()

            self.category_resources[category] = {
                'category_dir': category_dir,
                'images_root': images_root,
                'graphs_dir': graphs_dir,
                'scenario_dirs': scenario_dirs,
                'csv_path': csv_path,
                'csv_file': csv_file,
                'csv_writer': csv_writer,
                'sample_numbers': [],
                'scenario_labels': [],
                'kg1_values': [],
                'kg2_values': [],
                'total_kg_values': [],
                'center_cm_values': [],
                'sync_delta_values': [],
            }

    # =========================================================================
    # INTERACTIVE COLLECTION SEQUENCE
    # =========================================================================

    def collection_prompt_loop(self):
        try:
            print('\n' + '=' * 72)
            print('SPECIAL OCCUPANT DATA COLLECTION')
            print('=' * 72)
            print('Each saved sample = 1 synchronized image + load-cell values.')
            print('Static / occlusion / lighting scenarios: 1 sample per ENTER.')
            print('Dynamic scenarios: 20 consecutive samples per ENTER.')
            print('=' * 72 + '\n')

            for category_info in COLLECTION_PLAN:
                category = category_info['category']
                category_folder = category_info['folder']

                print('\n' + '#' * 72)
                print(f'CATEGORY: {category}')
                print('#' * 72)

                for scenario_name, target_samples in category_info['scenarios']:
                    if not rclpy.ok():
                        return

                    if target_samples == 1:
                        prompt = (
                            f'Press ENTER for {category}: '
                            f'{scenario_name} data set...'
                        )
                    else:
                        prompt = (
                            f'Press ENTER to collect {target_samples} samples for '
                            f'{category}: {scenario_name}...'
                        )

                    input('\n' + prompt)

                    if not rclpy.ok():
                        return

                    self.start_capture(
                        category=category,
                        category_folder=category_folder,
                        scenario=scenario_name,
                        target_samples=target_samples
                    )

                    # Wait until the ROS callback has collected the requested samples.
                    self.capture_complete.wait()
                    self.capture_complete.clear()

                    print(
                        f'COMPLETED: {category} -> {scenario_name} '
                        f'({target_samples} sample(s))'
                    )

            # All requested scenarios completed.
            self.collection_finished = True
            self.finalize_files_and_graphs()

            print('\n' + '=' * 72)
            print('ALL DATA COLLECTION COMPLETED')
            print(f'Total synchronized samples: {self.global_sample_count}')
            print(f'Dataset saved at: {self.session_dir}')
            print('=' * 72 + '\n')

            self.get_logger().info('All requested datasets collected successfully.')
            self.get_logger().info(f'Total samples: {self.global_sample_count}')
            self.get_logger().info(f'Dataset saved at: {self.session_dir}')

            # End the ROS process automatically after everything is safely saved.
            if rclpy.ok():
                rclpy.shutdown()

        except EOFError:
            self.get_logger().error(
                'Terminal input is not available. Run this node in an interactive terminal.'
            )
        except KeyboardInterrupt:
            self.get_logger().info('Data collection interrupted by user.')
        except Exception as error:
            self.get_logger().error(f'Prompt loop error: {error}')

    def start_capture(self, category, category_folder, scenario, target_samples):
        with self.state_lock:
            self.current_category = category
            self.current_category_folder = category_folder
            self.current_scenario = scenario
            self.current_scenario_folder = safe_folder_name(scenario)
            self.current_target_samples = target_samples
            self.current_scenario_count = 0
            self.active_capture = True

        self.get_logger().info(
            f'ARMED | {category} | {scenario} | '
            f'capturing {target_samples} synchronized sample(s)'
        )

    # =========================================================================
    # ROS CALLBACK
    # =========================================================================

    def sync_packet_callback(self, msg):
        with self.state_lock:
            if not self.active_capture or self.collection_finished:
                return

            try:
                category = self.current_category
                scenario = self.current_scenario
                target_samples = self.current_target_samples

                # ----------------------------------------------------------
                # Sample counters
                # ----------------------------------------------------------
                self.current_scenario_count += 1
                scenario_sample_id = self.current_scenario_count

                self.global_sample_count += 1
                global_sample_id = self.global_sample_count

                # ----------------------------------------------------------
                # Packet timestamp
                # ----------------------------------------------------------
                packet_sec = msg.header.stamp.sec
                packet_nanosec = msg.header.stamp.nanosec
                packet_timestamp_ns = (
                    packet_sec * 1_000_000_000
                    + packet_nanosec
                )

                # ----------------------------------------------------------
                # Original image timestamp
                # ----------------------------------------------------------
                image_sec = msg.image.header.stamp.sec
                image_nanosec = msg.image.header.stamp.nanosec
                image_timestamp_ns = (
                    image_sec * 1_000_000_000
                    + image_nanosec
                )

                # ----------------------------------------------------------
                # Image destination
                # ----------------------------------------------------------
                resources = self.category_resources[category]
                scenario_image_dir = resources['scenario_dirs'][scenario]

                image_filename = (
                    f'{safe_folder_name(scenario)}_'
                    f'{scenario_sample_id:03d}_'
                    f'{image_timestamp_ns}.jpg'
                )

                image_path = os.path.join(
                    scenario_image_dir,
                    image_filename
                )

                # ----------------------------------------------------------
                # Convert and save synchronized image
                # ----------------------------------------------------------
                cv_image = self.bridge.imgmsg_to_cv2(
                    msg.image,
                    desired_encoding='bgr8'
                )

                image_saved = cv2.imwrite(image_path, cv_image)

                if not image_saved:
                    # Undo counters so a failed image does not count as a sample.
                    self.current_scenario_count -= 1
                    self.global_sample_count -= 1
                    self.get_logger().error(
                        f'Failed to save image: {image_path}'
                    )
                    return

                # ----------------------------------------------------------
                # Synchronized load-cell values
                # ----------------------------------------------------------
                kg1 = float(msg.kg1)
                kg2 = float(msg.kg2)
                total_kg = float(msg.total_kg)
                center_cm = float(msg.center_cm)
                sync_delta = float(msg.sync_delta)

                image_relative_path = os.path.relpath(
                    image_path,
                    self.session_dir
                )

                # ----------------------------------------------------------
                # Save one row to this category's CSV
                # ----------------------------------------------------------
                resources['csv_writer'].writerow([
                    global_sample_id,
                    category,
                    scenario,
                    scenario_sample_id,

                    packet_sec,
                    packet_nanosec,
                    packet_timestamp_ns,

                    image_sec,
                    image_nanosec,
                    image_timestamp_ns,

                    image_filename,
                    image_relative_path,

                    kg1,
                    kg2,
                    total_kg,
                    center_cm,
                    sync_delta
                ])
                resources['csv_file'].flush()

                # ----------------------------------------------------------
                # Store values for category graphs
                # ----------------------------------------------------------
                category_sample_number = len(resources['sample_numbers']) + 1

                resources['sample_numbers'].append(category_sample_number)
                resources['scenario_labels'].append(scenario)
                resources['kg1_values'].append(kg1)
                resources['kg2_values'].append(kg2)
                resources['total_kg_values'].append(total_kg)
                resources['center_cm_values'].append(center_cm)
                resources['sync_delta_values'].append(sync_delta)

                # ----------------------------------------------------------
                # Terminal output
                # ----------------------------------------------------------
                self.get_logger().info(
                    f'SAVED | {category} | {scenario} | '
                    f'{scenario_sample_id}/{target_samples} | '
                    f'kg1={kg1:.2f} | kg2={kg2:.2f} | '
                    f'total={total_kg:.2f} kg | '
                    f'center={center_cm:.2f} cm | '
                    f'Delta_t={sync_delta:.4f} s'
                )

                # ----------------------------------------------------------
                # Pause automatically after this scenario is complete
                # ----------------------------------------------------------
                if self.current_scenario_count >= target_samples:
                    self.active_capture = False
                    self.capture_complete.set()

            except Exception as error:
                self.get_logger().error(
                    f'Error while saving synchronized sample: {error}'
                )

    # =========================================================================
    # GRAPH GENERATION
    # =========================================================================

    def finalize_files_and_graphs(self):
        if self.files_finalized:
            return

        self.files_finalized = True

        for category, resources in self.category_resources.items():
            try:
                if not resources['csv_file'].closed:
                    resources['csv_file'].flush()
                    resources['csv_file'].close()

                self.create_category_graphs(category, resources)

            except Exception as error:
                self.get_logger().error(
                    f'Error finalizing {category}: {error}'
                )

    def create_category_graphs(self, category, resources):
        sample_numbers = resources['sample_numbers']

        if not sample_numbers:
            self.get_logger().warn(
                f'No samples available for graphs: {category}'
            )
            return

        graphs_dir = resources['graphs_dir']

        # ------------------------------------------------------------------
        # Graph 1: Load-cell weights
        # ------------------------------------------------------------------
        plt.figure(figsize=(10, 6))
        plt.plot(sample_numbers, resources['kg1_values'], label='Load Cell 1')
        plt.plot(sample_numbers, resources['kg2_values'], label='Load Cell 2')
        plt.plot(sample_numbers, resources['total_kg_values'], label='Total Weight')
        plt.xlabel('Sample Number')
        plt.ylabel('Weight (kg)')
        plt.title(f'{category} - Load Cell Data')
        plt.legend()
        plt.grid(True)
        plt.tight_layout()
        plt.savefig(os.path.join(graphs_dir, 'loadcell_weight_graph.png'))
        plt.close()

        # ------------------------------------------------------------------
        # Graph 2: Occupant center position
        # ------------------------------------------------------------------
        plt.figure(figsize=(10, 6))
        plt.plot(sample_numbers, resources['center_cm_values'])
        plt.axhline(0.0, linewidth=1)
        plt.xlabel('Sample Number')
        plt.ylabel('Center Position (cm)')
        plt.title(f'{category} - Occupant Center Position')
        plt.grid(True)
        plt.tight_layout()
        plt.savefig(os.path.join(graphs_dir, 'center_position_graph.png'))
        plt.close()

        # ------------------------------------------------------------------
        # Graph 3: Synchronization delta
        # ------------------------------------------------------------------
        plt.figure(figsize=(10, 6))
        plt.plot(sample_numbers, resources['sync_delta_values'])
        plt.xlabel('Sample Number')
        plt.ylabel('Synchronization Delta (seconds)')
        plt.title(f'{category} - Camera / Load Cell Synchronization')
        plt.grid(True)
        plt.tight_layout()
        plt.savefig(os.path.join(graphs_dir, 'sync_delta_graph.png'))
        plt.close()

        self.get_logger().info(
            f'Graphs created for category: {category}'
        )

    # =========================================================================
    # CLEAN SHUTDOWN
    # =========================================================================

    def destroy_node(self):
        self.active_capture = False
        self.finalize_files_and_graphs()
        super().destroy_node()


# =============================================================================
# MAIN
# =============================================================================

def main(args=None):
    rclpy.init(args=args)
    node = SpecialDataRecorderNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Recording stopped manually.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
