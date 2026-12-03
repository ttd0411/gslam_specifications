# GSLAM Server: Online Semantic Gaussian Mapping Backend

`gslam_server` is the backend mapping and operator service for GSLAM. It receives robot-side SLAM keyframes, RGB-D observations, posegraph updates, telemetry, and H.264 video, then maintains an online Gaussian Splatting scene, exploration state, scene checkpoints, and dashboard-facing runtime state.

The server is designed as the global reasoning side of the robot stack. The robot remains responsible for real-time perception, localization, learned local navigation, and safety filtering, while the backend handles heavier asynchronous work: online reconstruction, scene inspection, checkpoint management, semantic post-processing, and exploration goal generation.

![Server mapping demo](../assets/server_mapping_demo.gif)

## Overview

- **Online Gaussian Splatting mapping:** incrementally reconstructs a 3D scene from SLAM keyframes and RGB-D observations instead of relying on an offline reconstruction batch.
- **Robot communication boundary:** manages robot registration, WebSocket session commands, TCP keyframe/posegraph event ingress, telemetry, and UDP H.264 video preview.
- **Operator dashboard:** exposes robot status, stream health, mapping progress, scene snapshots, checkpoint controls, and exploration state from one browser interface.
- **Checkpointable scene state:** exports and reloads Gaussian scenes for inspection, replay, evaluation, and later semantic labeling.
- **Exploration feedback:** converts observed free/occupied space into frontier-style goal missions that can be sent back to the robot.
- **Semantic mapping path:** supports an offline open-vocabulary labeling workflow over reconstructed Gaussian scenes.

## System Architecture

The backend is organized around four runtime boundaries: robot ingress, session/control services, online mapping services, and operator-facing API/UI routes.

![Server system architecture](../assets/server_architecture.png)

| Module | Responsibility |
| --- | --- |
| Robot session service | Registers robots, maintains session state, receives telemetry, and sends commands back to the robot |
| Event ingress | Receives keyframes, posegraph updates, RGB-D payloads, and telemetry over the robot event channel |
| Video ingress | Receives compressed H.264 video for low-latency operator preview |
| Online GS mapping | Registers incoming RGB-D observations, updates Gaussian scene state, and refreshes scene snapshots |
| Background optimization | Improves the Gaussian scene asynchronously while new robot events continue to arrive |
| Exploration map | Maintains traversability/evidence state and generates frontier-style goals |
| Checkpoint service | Saves, lists, and reloads scene artifacts for recovery and later analysis |
| Operator dashboard | Presents robot state, stream status, mapping progress, snapshots, and exploration state |
| Semantic labeling | Runs post-reconstruction object/region labeling over checkpointed scenes |

## Online Mapping Pipeline

The mapping server uses the robot's SLAM output as the reconstruction signal. It does not redo visual tracking on the server. Instead, cuVSLAM keyframes and posegraph events provide compact, high-value mapping updates:

```text
SLAM keyframe + RGB-D observation
  -> TCP event ingress
  -> scene/keyframe registration
  -> Gaussian insertion from depth
  -> asynchronous optimization
  -> dashboard snapshot and checkpoint artifact
  -> optional exploration goal
```

This design keeps real-time control on the robot while allowing the backend to spend more compute on map quality, visualization, and global reasoning.

| Feature | Purpose |
| --- | --- |
| Keyframe/posegraph event model | Uses SLAM structure as the mapping trigger instead of treating every video frame equally |
| Bounded mapping queue | Prevents unbounded memory growth when incoming events exceed mapping throughput |
| Mapping/optimization separation | Keeps event handling responsive while reconstruction optimization runs in the background |
| Backpressure stop request | Allows the backend to request a robot pause when the optimizer backlog reaches its limit |
| Scene snapshots | Provides dashboard-friendly map state without exposing raw optimizer internals |
| Checkpoint export/load | Makes mapping runs recoverable, inspectable, and reusable for later processing |

## Semantic Mapping

Semantic mapping is handled as a post-processing path over checkpointed Gaussian scenes. This keeps online reconstruction responsive while still enabling a semantic map representation for object/region memory.

```text
checkpointed Gaussian scene
  -> render registered keyframe views
  -> apply open-vocabulary recognition and segmentation models
  -> vote labels back onto Gaussian primitives
  -> export semantic scene artifact
```

The intended semantic layer connects geometry to higher-level robot use cases:

| Capability | Use |
| --- | --- |
| Object and region labels | Make reconstructed areas queryable by semantic category |
| Open-vocabulary recognition | Avoid a fixed closed-set label taxonomy during scene annotation |
| Map-frame grounding | Convert semantic targets into robot navigation goals |
| Scene summaries | Provide operator-facing descriptions of reconstructed spaces |

## Evaluation
