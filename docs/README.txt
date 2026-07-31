# ROS 2 Occupant Sensor Synchronization Pipeline

![ROS 2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04%20LTS-orange)
![Python](https://img.shields.io/badge/Python-3.10+-yellow)
![Raspberry Pi](https://img.shields.io/badge/Platform-Raspberry%20Pi%204-red)
![License](https://img.shields.io/badge/License-Apache%202.0-green)

## Overview

This project presents a **ROS 2 Jazzy based multi-sensor synchronization pipeline** developed for occupant monitoring research. The system synchronizes data from a **Gemini RGB camera** and **HX711-based load cells** running on a Raspberry Pi 4 and publishes them as a single synchronized ROS 2 message.

The synchronized data can be streamed to downstream perception modules or recorded as an offline dataset for machine learning and computer vision applications.

---

## Features

- Live Gemini RGB camera publishing
- Live HX711 load-cell acquisition
- Timestamp-based sensor synchronization
- ROS 2 ApproximateTimeSynchronizer
- Custom ROS 2 message definitions
- Synchronized packet generation
- Automatic dataset recording
- Automatic image saving
- CSV data logging
- Synchronization quality monitoring
- Offline dataset generation

---

## System Architecture

```
Gemini Camera
        │
        ▼
live_gemini_camera_publisher
        │
        │
        ▼
ApproximateTimeSynchronizer
        ▲
        │
live_hx711_loadcell_publisher
        │
        ▼
OccupantSyncPacket
        │
        ▼
Data Recorder
        │
        ├── Images (.jpg)
        ├── CSV
        └── Validation Graphs
```

---

## Hardware

- Raspberry Pi 4 (8 GB)
- Orbbec Gemini Camera
- HX711 ADC Modules
- Load Cells
- USB Storage

---

## Software

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Python 3
- OpenCV
- cv_bridge
- message_filters
- NumPy
- Matplotlib

---

## ROS 2 Nodes

### live_gemini_camera_publisher

Publishes RGB images from the Gemini camera.

**Topic**

```
/camera/image_raw
```

**Message Type**

```
sensor_msgs/Image
```

---

### live_hx711_loadcell_publisher

Reads calibrated load-cell values and publishes

- Left Load Cell
- Right Load Cell
- Total Weight
- Center Position

**Topic**

```
/loadcell_stamped
```

---

### sync_node

Synchronizes camera and load-cell messages using

```
message_filters::ApproximateTimeSynchronizer
```

Outputs a single synchronized message.

**Published Topic**

```
/occupant_sync_packet
```

---

### data_recorder_node

Subscribes to

```
/occupant_sync_packet
```

Automatically stores

- Images
- CSV
- Timestamp information
- Load-cell values
- Synchronization delta

and generates validation graphs after recording.

---

## Custom ROS Messages

### LoadCellStamped.msg

Contains

- Header
- Left Load Cell
- Right Load Cell
- Total Weight
- Center Position

---

### OccupantSyncPacket.msg

Contains

- ROS Header
- Camera Image
- Load Cell Data
- Synchronization Delta

---

## Synchronization Method

The synchronization pipeline uses the official ROS 2 **message_filters** package together with **ApproximateTimeSynchronizer**.

Each incoming sensor message contains a ROS timestamp.

The synchronizer matches camera and load-cell messages that fall within the configured synchronization tolerance (slop). After a successful match, the node computes the timestamp difference (`sync_delta`) and publishes a unified `OccupantSyncPacket`.

This approach enables robust synchronization even when sensors publish asynchronously.

---

## Dataset Recording

The recorder automatically creates

```
session_xxxxx/
```

containing

```
images/

synchronized_data.csv

loadcell_weight_graph.png

center_position_graph.png

sync_delta_graph.png
```

---

## Repository Structure

```
ros2-occupant-sensor-pipeline/

│
├── occupant_sensor_msgs
│   ├── msg
│   ├── CMakeLists.txt
│   └── package.xml
│
├── occupant_sensor_pipeline
│   ├── launch
│   ├── config
│   ├── resource
│   ├── setup.py
│   ├── package.xml
│   └── occupant_sensor_pipeline
│
├── docs
│
├── README.md
│
└── LICENSE
```

---

## Build

```bash
mkdir -p ~/occupant_ws/src

cd ~/occupant_ws/src

git clone <repository-url>

cd ..

colcon build

source install/setup.bash
```

---

## Run

Launch the complete pipeline

```bash
ros2 launch occupant_sensor_pipeline occupant_pipeline.launch.py
```

Record synchronized data

```bash
ros2 run occupant_sensor_pipeline data_recorder_node
```

---

## Validation

The project was validated using ROS 2 command-line tools.

Validation included

- Topic frequency
- Topic bandwidth
- Synchronization delta
- CPU usage
- Memory usage
- RQT Graph
- RQT Image View

---

## Example Output

After synchronization, every published packet contains

- Camera Image
- Left Load Cell
- Right Load Cell
- Total Weight
- Center Position
- Synchronization Delta

---

## Limitations

- Camera intrinsic and extrinsic calibration are **not directly implemented** in the current pipeline. The project assumes the camera provides geometrically usable images, while camera calibration is expected to be performed separately if required by downstream vision algorithms.

- Synchronization relies on **ApproximateTimeSynchronizer**, which allows timestamp matching within a configurable tolerance rather than enforcing hard real-time synchronization.

- The current implementation is designed for **two load cells**. Additional sensors would require modifications to the custom message definitions and synchronization pipeline.

- The system has been validated on a **Raspberry Pi 4** using the specified hardware configuration. Performance may vary on different embedded platforms.

---

## Future Improvements

- Camera calibration integration
- Hardware timestamp support
- Multi-camera synchronization
- Additional seat pressure sensors
- Dynamic synchronization parameter tuning
- ROS 2 Lifecycle Nodes
- ROS 2 component-based architecture
- Real-time visualization dashboard

---

## Acknowledgements

This project was developed as part of an Engineering Project at Technische Hochschule Ingolstadt (THI).

Special thanks to the project supervisors and team members for their guidance and collaboration during the development and validation of the synchronization pipeline.

---

## License

This project is released under the Apache 2.0 License.