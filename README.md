# GSLAM: Learning-Based Navigation & Semantic Mapping System

---

## 1. Overview

GSLAM is an end-to-end mobile robot project that connects sim-to-real RL navigation, ROS 2/Isaac ROS onboard autonomy, visual-SLAM keyframe streaming, differential-drive control, and semantic Gaussian Splatting mapping into one deployable robot stack.

### Features

- Sim-to-real navigation pipeline with Isaac Lab, PPO, behavior-cloning warm start, curriculum learning, dynamic obstacles, and domain randomization.
- ROS 2 Jetson runtime using Isaac ROS components, composable nodes, NITROS integrated pipelines, Dockerized development/deployment, and rosbag replay for heavy sim/perception messages.
- Custom Isaac ROS Visual SLAM wrapper that exposes internal cuVSLAM pose-graph/keyframe updates for downstream semantic mapping.
- Robot-to-server transport split by purpose: TCP event stream for keyframes/telemetry, UDP GStreamer H.264 stream for video, and WebSocket/REST for session commands.
- Semantic Gaussian Splatting backend inspired by ARTDECO-style reconstruction and open-set semantic GS ideas, using robot-side visual SLAM and depth as mapping inputs.
- Differential-drive MCU controller with kinematic model, feedforward + PI wheel dynamics, UART DMA packet handling, telemetry, BSP boundaries, and tuning workflow.

![GSLAM system overview](assets/gslam_system_overview.gif)

---

## 2. System Design

GSLAM is designed as a unified autonomy stack where navigation, mapping, and robot I/O are co-designed. The system is developed in simulation but deployed across three layers: onboard runtime, embedded control, and a companion mapping server. The design is driven by three constraints: mapping accuracy, dynamic interaction, and real-time deployment.

The system is organized around two primary components:

- **Onboard runtime (robot)** — sensing, depth, localization, policy inference, and real-time control
- **Companion server** — semantic mapping, storage, and operator command/dashboard services  

![System Pipeline](assets/arch.jpg)

The key system boundary is the SLAM-to-mapping interface: mapping is triggered by keyframes and posegraph updates rather than raw frame streams. This allows the robot to operate in real time while treating mapping as an asynchronous backend process driven by SLAM state.

## 3. Development Stages

GSLAM is implemented as a set of modular components aligned with the system architecture. Each repository represents a subsystem in the autonomy stack and can be developed and validated independently while integrating into the full pipeline at runtime.

The repositories below cover the onboard runtime, backend mapping system, RL training pipeline, and low-level controller. Each includes a dedicated README describing implementation details, design decisions, and component-specific experiments.

| Component | Role | Highlights |
| --- | --- | --- |
| [gslam_onboard](gslam_onboard/README.md) | Robot runtime on Jetson | Real-time perception, SLAM integration, TensorRT policy inference, and multi-channel streaming |
| [gslam_server](gslam_server/README.md) | Semantic Gaussian Splatting backend | Keyframe-driven mapping, Gaussian scene reconstruction, event/video ingestion, and web visualization |
| [gslam_nav2d_rl](gslam_nav2d_rl/README.md) | RL training pipeline | PPO training, behavior cloning warm start, curriculum design, and sim-to-real transfer |
| [gslam_controller](gslam_controller/README.md) | Low-level control (STM32) | Differential-drive control, encoder feedback, PI tuning, and UART protocol boundary |

### 3.1 Sim-First Onboard Development

![Sim-first onboard perception](assets/onboard.gif)

The onboard stack is developed first in simulation so heavy perception and streaming paths can be tested before real-robot deployment. Isaac Sim provides the robot scene, camera streams, IMU, clock, and TF/topic publication through Action Graph. The ROS 2 stack then runs the same major runtime components expected on the robot: image rectification, ESS disparity/depth, visual-inertial SLAM, localization, local navigation/policy control, and stream publishing.

This sim-first loop is useful because failures in camera conventions, timestamps, frame IDs, depth alignment, posegraph updates, and server streaming can be debugged without risking hardware. Rosbag replay is used as a second layer of debugging for heavy camera/depth/SLAM messages, so the same runtime path can be inspected repeatedly without rerunning a full Isaac Sim session. See [gslam_onboard](gslam_onboard/README.md) for the ROS 2, Isaac ROS, NITROS, replay, and transport details.

### 3.2 Server with Gaussian Mapping Service

![Server mapping demo](assets/server_mapping_demo.gif)

*Server mapping demo: replayed robot events and keyframes update stream health, telemetry, mapping counters, and the Gaussian map viewer through the companion backend.*

The server receives robot data through separate channels based on the type of information being sent. REST and WebSocket handle robot registration, session control, stream start/stop commands, and goal directives. TCP carries structured robot events such as mapper frames, posegraph updates, keyframe metadata, and telemetry. UDP GStreamer/RTP carries the low-latency H.264 visual stream.

The mapping side consumes selected mapper frames and keyframe-triggered updates rather than treating every camera frame as equally important. Tracking and keyframe selection are handled on the robot by the customized Isaac ROS/cuVSLAM backend. The server uses those inputs to schedule Gaussian mapping jobs, maintain checkpoints/snapshots, and expose the map through a web viewer. See [gslam_server](gslam_server/README.md) for the event model and backend architecture.

### 3.3 RL Training Workflow

![Carter RL baseline](assets/nav2d_rl.gif)

The RL pipeline starts with Carter because it is a stable NVIDIA reference platform and a useful environment-design target. Carter training is used for reward shaping, curriculum debugging, and expert behavior collection. In simple scenes and low-dynamic environments, the expert policy can validate that rewards, observations, goals, obstacle placement, and termination logic are coherent.

The limitation appears in harder dynamic environments. A feedforward policy that sees only the current scan can react to where obstacles are now, but it cannot reliably infer obstacle velocity or intent. This is why the Carter expert is treated as a behavior source rather than the final deployed policy. Its rollouts are used for behavior-cloning warm start, then the student policy for the turtle/GSLAM robot can migrate toward richer temporal reasoning.

#### Policy Migration with BC: Scan Stacking and GRU/LSTM

The policy migration is designed as an ablation path rather than a single fixed architecture.

| Policy Stage | Observation / Memory | Purpose |
| --- | --- | --- |
| Carter expert MLP | Single current scan | Stable reward shaping and expert data source |
| Student BC warm start | Carter rollouts transferred to turtle/GSLAM policy | Avoid cold-start exploration for the target robot |
| Feedforward student with scan stacking | Short temporal scan history | Lets the MLP infer obstacle motion from recent frames |
| Recurrent student policy | Single scan plus hidden state | Tests whether learned memory can replace explicit frame stacking |

The comparison below uses the tail metrics from training/evaluation runs to compare the target turtle/GSLAM policy variants. The recurrent policies perform slightly better than explicit scan stacking on final success and tail success, with GRU giving the best overall result in this run.

| Policy | Final Success | Goals reached / Episode | Collision | Stuck |
| --- | ---: | ---: | ---: | ---: |
| Turtle GRU | 0.6109 | 7.8932 | 0.2806 | 0.0000 |
| Turtle LSTM | 0.5928 | 7.6934 | 0.2978 | 0.0014 |
| Turtle Stack | 0.5818 | 7.8370 | 0.2788 | 0.0015 |

The expected reason recurrent policies can perform better in high-dynamic scenes is that memory can preserve short-term motion context without forcing the observation vector to carry every past scan explicitly.

### 3.4 Real-Robot Calibration And Domain Randomization

![Real-robot calibration](assets/DR.gif)

The simulation-side policy and domain-randomization hooks are implemented. The remaining hardware-dependent step is collecting real command response, wheel odometry, sensor latency, command latency, control noise, wheel slip, and depth/scan noise from the physical robot. Those measurements define the randomization ranges used during final validation and any additional robustness tuning.

The current portfolio demonstrates the system architecture, simulated runtime, robot-to-server streaming, Gaussian mapping viewer, and simulation training workflow. Real-robot tuning and final sim-to-real validation are the remaining milestones.
