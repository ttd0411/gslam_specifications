# GSLAM Onboard ROS 2 Stack

---

## 1. Overview

`gslam_onboard` is the ROS 2/Jetson runtime layer for GSLAM. It connects Isaac ROS perception, the customized cuVSLAM keyframe stream, path-driven local autonomy, Nav2 safety filtering, UART robot IO, and robot-to-server streaming into the deployable robot-side stack.

### Features

- Isaac ROS pipeline with stereo rectification, ESS disparity/depth, visual-inertial SLAM, NITROS bridge support, composable nodes, and Jetson-oriented Docker images.
- Modified Isaac ROS Visual SLAM wrapper that publishes cuVSLAM pose graph/keyframe updates for semantic Gaussian mapping.
- Isaac Sim testing path using Action Graph ROS 2 publishers for the Carter platform, with rosbag replay for heavy stereo/depth/SLAM messages.
- Path-driven navigation runtime that consumes companion-planned paths, selects short-horizon local goals, and runs TensorRT policy inference for actors trained in [gslam_nav2d_rl](../gslam_nav2d_rl/README.md).
- Lightweight Nav2 safety layer with velocity smoothing and collision monitoring over a depth-derived 3D safety cloud before commands reach the robot base.
- Selectable deployment profiles for full Jetson Orin autonomy, companion-PC autonomy, backend-connected simulation, and local-only simulation.
- Robot IO bridge for Jetson-to-MCU velocity commands and MCU-to-Jetson wheel odometry, telemetry, battery, metrics, and faults.
- Robot-to-server transport using REST/WebSocket for session commands, TCP for mapping events, and UDP GStreamer/RTP H.264 for video.

---

## 2. Isaac Sim Robot Development

![Onboard sim perception replay](../assets/onboard_sim_perception.gif)

The first onboard milestone is making Isaac Sim behave like a controllable robot data source. GSLAM starts from NVIDIA Carter because it is already available in Isaac Sim, has a known mobile-robot setup, and gives a stable baseline for validating ROS 2 communication before moving to the custom turtle/GSLAM robot model.

The Carter scene is configured with camera, IMU, clock, TF, and robot-state publication through Isaac Sim Action Graph. A small ROS 2 teleoperation launch sends velocity commands back into the simulated robot, while RViz2 verifies that image, depth, TF, and odometry streams update as the robot moves. This establishes the same control/sensing loop expected from real hardware: the robot side produces sensor data and accepts velocity commands, while the ROS 2 side behaves like the Jetson runtime.

Once the sim-to-ROS path is stable, representative camera/depth/SLAM data is recorded into rosbag. Replay becomes the second development loop, so perception, localization, keyframe streaming, and server ingestion can be debugged repeatedly without keeping Isaac Sim running.

---

## 3. Robot Onboard Perception & Autonomy

The ROS 2 runtime is organized around the same modules used for deployment. Isaac Sim or Jetson sensors provide the raw inputs; Isaac ROS components handle GPU-heavy image/depth processing; the customized visual-SLAM node exposes odometry plus keyframe/posegraph events; navigation consumes companion-planned paths, localization, and depth-derived obstacle observations; streaming and IO nodes send selected robot state to the companion server.

NITROS bridge and Isaac ROS components are used where the data path is GPU-heavy. This keeps the simulation workflow close to the intended Jetson runtime: images are rectified, stereo depth is produced through ESS/disparity components, visual-inertial SLAM estimates motion and keyframes, and downstream nodes consume localization, depth, and frame data for navigation and mapping. The onboard navigation stack keeps global planning on the companion server while the robot runtime handles local goal selection, reactive RL control, velocity smoothing, and collision filtering before forwarding commands to the MCU. The whole onboard autonomy stack can be summarized by the following ros2 graph:

![Onboard ROS graph](../assets/onboard_ros_graph.png)

---

### Runtime Components

| Package / Node Source | Role In GSLAM |
| --- | --- |
| `isaac_ros_image_proc` / `RectifyNode` | Rectifies left/right camera streams before visual SLAM and depth |
| `isaac_ros_ess` / `ESSDisparityNode` | Generates stereo disparity for dense depth |
| `isaac_ros_stereo_image_proc` / `DisparityToDepthNode` | Converts disparity output into depth images |
| `isaac_ros_nitros_bridge_ros2` / `ImageConverterNode` | Bridges ROS 2 image topics into NITROS-compatible GPU image paths |
| `isaac_ros_argus_camera` / `ArgusStereoNode` | Jetson camera driver path for deployment |
| `isaac_ros_h264_encoder` / `EncoderNode` | Optional Isaac ROS H.264 encode path for compressed image transport |
| `gslam_visual_slam` / `VisualSlamNode` | Customized Isaac ROS Visual SLAM wrapper with cuVSLAM posegraph/keyframe publication |
| `robot_localization` / `ekf_node` | Fuses visual odometry, IMU yaw, and wheel twist into filtered odometry |
| `gslam_nav` | Path mission handling, local goal selection, TensorRT policy inference, depth observation processing, and Nav2 safety integration |
| `nav2_velocity_smoother` / `nav2_collision_monitor` | Smooths raw policy commands and applies a final collision safety gate before robot IO |
| `gslam_io` | UART bridge and server session client |
| `gslam_streaming` | TCP event stream and UDP GStreamer video stream |

The important custom perception addition is `gslam_visual_slam`. Upstream Isaac ROS Visual SLAM already produces odometry, but the semantic mapping server needs keyframe identities and pose graph corrections. GSLAM wraps cuVSLAM pose-graph access so downstream ROS 2 subscribers and the server stream can receive keyframe-level mapping events instead of treating every image frame as equal.

The navigation layer is intentionally split between deliberative planning and onboard safety. The companion server computes the reference path from the map; the robot receives that path over the session channel and selects a local lookahead goal for the RL controller. A shared depth-processing node converts the stereo depth image into both compact scan-band observations for the policy and a sparse 3D point cloud for Nav2 Collision Monitor. The final command path is policy output, mission-level gating, velocity smoothing, collision monitoring, and then UART output to the MCU.

The same codebase supports multiple deployment profiles rather than a single fixed topology. `orin_deploy` runs the full robot-side stack on a Jetson Orin: camera ingress, Isaac ROS perception, visual SLAM, local navigation, Nav2 safety filtering, streaming, and direct UART control. `companion_deploy` runs the heavy ROS 2 perception/localization/navigation graph on a companion PC, with sensor ingress provided by a lightweight Nano streamer. For development, `sim_with_server` keeps backend session control in the loop, while `sim_local` runs the autonomy stack without an external backend using a mock path publisher.

---

## 4. Communication Contracts

### 4.1 Jetson To Server: Session, Events, And Video

The server link is the first communication path developed in simulation because it can be validated with Isaac Sim and rosbag replay before the physical MCU boundary is finalized. It separates command/control, event metadata, and video frames because each path has different latency and reliability needs.

| Path | Transport | Purpose |
| --- | --- | --- |
| Registration/session | REST + WebSocket | Robot registration, persistent robot ID, start/stop stream commands, path mission commands |
| Mapping events | TCP | Typed binary events: mapper frame, posegraph update, robot telemetry |
| Video stream | UDP GStreamer/RTP H.264 | Low-latency visual stream from robot to backend/operator view |
| Nano command downlink | TCP JSON | Companion-to-Nano `cmd_vel.v1` stream for thin robot-side deployments |

Event wire messages use a `GSEV` magic value, version, message type, payload size, and payload. Message types currently separate mapper frames, posegraph updates, and robot telemetry. The streaming node also matches RGB/depth messages near the keyframe timestamp so posegraph updates can carry useful mapper-frame data.

### 4.2 Modified Isaac ROS Visual SLAM Wrapper

The upstream Isaac ROS Visual SLAM node uses cuVSLAM internally, but the mapping server needs more than ordinary odometry. It needs keyframe identities and pose graph corrections. GSLAM adds a `PoseGraphUpdateHelper` around cuVSLAM's pose graph layer.

| Added Behavior | Why It Matters |
| --- | --- |
| Reads cuVSLAM `PoseGraph` data layer | Accesses internal keyframe graph state |
| Tracks known keyframe IDs | Detects newly introduced keyframes |
| Tracks last published poses | Sends only new or meaningfully changed keyframe poses |
| Uses translation/rotation thresholds | Avoids streaming tiny pose jitter as map updates |
| Publishes `gslam_interfaces/msg/PosegraphUpdate` | Exposes keyframe and pose graph events to ROS 2 subscribers and the server stream |
| Uses reliable transient-local QoS | Helps late subscribers recover the latest posegraph state |

`PosegraphUpdate` carries the graph frame, child frame, changed keyframe poses, source timestamp for the new keyframe, and the new cuVSLAM keyframe ID. This is the main custom perception feature to highlight in interviews.

### 4.3 Jetson To MCU: UART

The UART path is intentionally simple: ROS publishes velocity commands; the bridge sends compact command packets to the MCU; the MCU returns wheel feedback and health telemetry.

| Direction | Purpose |
| --- | --- |
| Jetson to MCU | Velocity command frames derived from `cmd_vel`; optional direct-PWM debug frames during tuning |
| MCU to Jetson | Wheel odometry, commanded velocity echo, motor/control telemetry, battery, protocol counters, and fault flags |

The bridge republishes MCU feedback as ROS odometry, battery, telemetry, and metrics topics so localization, navigation, dashboards, and logs can consume the same robot state.

In the Orin profile, the UART bridge consumes the final locally filtered `cmd_vel` from the onboard autonomy stack. In the Nano + companion profile, the Nano process acts as a thin bridge: it streams stereo video, metadata, and wheel telemetry to the companion PC, listens for direct `(v, omega)` command packets, and forwards those commands to the same MCU UART protocol with a watchdog timeout.

### 4.4 Runtime Tooling

| Tooling | Role |
| --- | --- |
| Isaac Sim Action Graph | Publishes Carter stereo images, camera info, IMU, TF/clock, and robot topics into ROS 2 during sim bringup |
| Isaac ROS / NITROS | Keeps high-bandwidth perception paths compatible with NVIDIA GPU-oriented ROS components |
| Composable nodes | Runs perception/localization/streaming components with lower process overhead and consistent remaps |
| Docker images | Keep x86 development and Jetson deployment environments reproducible |
| rosbag replay | Replays heavy sim/perception messages to debug visual SLAM, depth, and streaming without rerunning Isaac Sim |
