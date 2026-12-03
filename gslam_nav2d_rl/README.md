# GSLAM 2D Navigation RL Pipeline Specification

---

## 1. Overview

This repository builds the sim-to-real RL navigation layer of GSLAM: an Isaac Lab pipeline that trains a 2D local navigation policy, transfers behavior from a stable Carter expert to the target GSLAM robot, and prepares the final actor for deployment under real-robot uncertainty.

### Features

- Isaac Lab `DirectRLEnv` task with explicit lifecycle hooks for reset, action processing, physics stepping, rewards, observations, and termination.
- Staged transfer pipeline: Carter PPO expert, expert rollout dataset, behavior cloning, GSLAM PPO adaptation, domain-randomized PPO, and optional distillation.
- Curriculum world generation with static clutter, dynamic obstacles, corridor clearance, hitbox-aware placement, and tunable difficulty levels.
- Policy observations based on temporal scan stacks, goal geometry, previous action, and robot twist.
- Diagnostic reward design that separates progress, heading, proximity, collision, stuck, stall, orbit, reverse, overflow, and command-smoothness terms.
- Qt observe app and TensorBoard metrics for validating environment correctness before trusting long training runs.
- Sim-to-real hooks for command latency, sensor latency, wheel slip, mass/friction scale, command bias/scale, scan dropout, range noise, and yaw bias.

---

## 2. Project Development Stages

![Pipeline](../assets/nav2d_pipeline.jpg)

| Stage | Objective | Output | Reason |
| --- | --- | --- | --- |
| Carter expert | Learn stable navigation behavior on a known platform | Expert policy checkpoint | Reduces early exploration cost and validates reward/world design |
| Expert collection | Convert expert rollouts into supervised data | Observation-action dataset | Creates a bridge between expert PPO and target robot PPO |
| BC warm start | Initialize target policy with a navigation prior | Warm-start actor checkpoint | Avoids cold-start exploration on the GSLAM robot |
| GSLAM robot PPO | Adapt policy to target robot kinematics and sensors | GSLAM robot policy | Learns target-specific dynamics and control limits |
| Real parameter collection | Measure command, odometry, and sensor mismatch | Calibration summaries | Grounds randomization in observed robot behavior |
| DR PPO | Improve robustness under sim-to-real uncertainty | Deployment candidate policy | Trains against latency, noise, scale, bias, slip, and mass variation |
| Deployment check | Validate onboard inference latency and control-loop stability | Runtime feasibility decision | Ensures the trained actor is practical for Jetson-class robot hardware |
| Policy distillation | Train a smaller student actor from the robust PPO teacher if needed | Compact deployment policy | Preserves learned behavior while reducing inference cost |

The environment follows the Isaac Lab `DirectRLEnv` lifecycle and keeps the task logic in explicit overridable methods. This makes the training loop easy to reason about: scene construction happens once, reset logic prepares vectorized episodes, and each step flows through action processing, physics application, termination, reward, and observation construction.

![Environment Lifecycle](../assets/nav2d_lifecycle.jpg)

The lifecycle includes a multi-goal mission queue rather than a one-goal episode. Reset pre-samples future goals, and _get_dones() advances or replaces the active goal when it is satisfied. This makes episodes longer and more continuous, gives the policy post-success reorientation experience, and better matches a robot receiving repeated local goals during navigation.

---

## 3. Environment Design

### 3.1 World And Obstacle System

The world controller owns goal state, curriculum state, and obstacle reset/step coordination. Obstacles are spawned as a reusable pool instead of recreated every episode. On reset, a subset of slots is activated, placed, and configured as static or dynamic.

| Component | Behavior |
| --- | --- |
| Environment bounds | Per-env walls constrain navigation and make collision outcomes explicit |
| Obstacle pool | Fixed rigid-object pool reused across resets to reduce scene churn |
| Static obstacles | Sampled around the robot with inter-object and goal clearance checks |
| Dynamic obstacles | Assigned waypoint motion presets, target speed processes, pauses, and heading alignment |
| Corridor clearance | Rejects obstacle placements that block the robot-to-goal or multi-goal corridor |
| Hitbox-aware placement | Uses 2D footprint support radii instead of only center-point distances |
| Curriculum levels | Control goal radius, obstacle count, dynamic ratio, and episode time limit |

Dynamic obstacles use waypoint tracks with constrained velocity, angular velocity, acceleration, optional pauses, and speed resampling. This gives the policy moving-obstacle exposure while keeping obstacle behavior interpretable and reproducible.

![World](../assets/nav2d_world.jpg)

The obstacle system uses a fixed pool of N obstacle slots that are spawned once and reused across resets. At reset time, the curriculum level selects how many slots are active, how many are dynamic, which geometry presets are eligible, and which motion presets can be assigned. Static slots are placed with hitbox and corridor-clearance checks. Dynamic slots receive waypoint motion presets and are updated every simulation step by resampling target velocity, applying acceleration limits, handling pauses, and writing the updated poses back to the simulator. This avoids expensive scene reconstruction while still producing diverse per-environment layouts.

### 3.2 Curriculum Training

The world is configured as curriculum phases rather than one fixed scene. Exact level names and thresholds can differ between experiments, but the training structure stays the same: start with goal-reaching behavior, add static obstacle pressure, introduce dynamic actors, then finish with a high-difficulty stress phase.

| Phase | Training Focus | Typical Scene Pressure |
| --- | --- | --- |
| Prologue | Learn to make progress toward local goals without obstacle avoidance dominating exploration | No obstacles; short local goals; basic heading/progress/reach behavior |
| Static-only curriculum | Learn obstacle clearance, corridor reasoning, and recovery from bad headings | Static clutter with increasing count, density, geometry variety, and corridor strictness |
| Static + dynamic curriculum | Learn to navigate while moving actors interrupt otherwise valid paths | Mixed static clutter and dynamic actors with tunable speed, pauses, and motion presets |
| Stress test | Expose the policy to the hardest combined failure modes before selecting deployment candidates | Dense clutter, multiple dynamic actors, tighter timing, and higher collision pressure |

`L0_prologue` is kept as a stable anchor because the robot needs an obstacle-free phase to learn goal progress before avoidance terms dominate. The final stress phase is often represented as an `L10_Hell`-style level, but its exact obstacle count and motion presets are experiment-specific.

The curriculum exposes scenario design as a configuration surface. Static geometry presets can include blocks, walls, pillars, overhang gates, U-traps, plus-cross obstacles, double pillars, L-corners, and barbell shapes. Dynamic motion presets can range from slow crossing actors to stop-go, jog/run, or sprint-like motion. This gives the policy a controlled sequence of failure modes: simple goal reaching, static avoidance, denser clutter, first moving obstacles, intermittent stop-go actors, hard mixed scenes, and final dynamic stress testing.

The root project README uses a compact RL workflow GIF to show the visual progression from curriculum scenes to policy comparison.

| Config Surface | Tunable Parameters |
| --- | --- |
| Curriculum | Start level, level success windows, pass success rate, level sampling, per-level episode duration |
| World | Goal distance range, goal queue length, replacement probability, environment spacing and margins |
| Obstacle generation | Obstacle count, dynamic ratio, spawn distance ranges, inter-object distance, corridor clearance |
| Obstacle motion | Waypoints, target-speed distribution, acceleration, angular velocity, pause ranges, reverse allowance |
| Robot model | Wheel radius, track width, velocity limits, acceleration limits, control response, sensor layout |
| RL weights | Progress, heading, proximity, stall, orbit, reverse, collision, action overflow, and command smoothness |
| Sim-to-real | Latency, wheel slip/friction, command scale/bias, sensor dropout, scan noise, yaw/range bias |

This makes the project more than a training script: a configurable RL testbed where world complexity, robot dynamics, reward shaping, diagnostics, and sim-to-real randomization are explicit system components.

### 3.3 Observation

| Field | Description | Purpose |
| --- | --- | --- |
| Temporal scan stack | Depth scan encoded as azimuth bins by vertical height bands and stacked over time | Compact obstacle perception and short-term motion context |
| Goal distance | Distance from robot to active goal | Primary navigation target signal |
| Goal bearing | Relative heading to active goal in robot body frame | Directional steering signal |
| Previous applied action | Last velocity command after control limits | Helps policy account for actuator lag and command smoothing |
| Robot twist | Base-frame linear and angular velocity | Provides dynamic state for control stability |

### 3.4 Action

The policy outputs two continuous actions. The action pipeline clamps raw actions, maps them through `tanh`, and converts them to differential-drive command space.

| Layer | Function |
| --- | --- |
| Raw PPO action | Unbounded actor output |
| Normalization | `tanh` maps action to canonical range |
| Command mapping | Maps canonical action to linear and angular velocity limits |
| Acceleration limiting | Applies max linear and angular acceleration |
| First-order response | Models command tracking lag |
| Wheel target conversion | Converts body velocity command to left/right wheel angular velocity |

For the GSLAM robot, the same high-level navigation task is reused, while robot-specific geometry, wheel radius, track width, velocity caps, control response, and sensor layout are configured separately.

### 3.5 Reward

The reward design is diagnostic-oriented. It separates successful navigation pressure from control pathologies that often appear in mobile robot RL.

| Reward Term | Description | Detail |
| --- | --- | --- |
| Progress | Reward reduction in goal distance | Positive progress is reduced near obstacles so the policy is not over-rewarded for driving aggressively through unsafe gaps |
| Goal | Sparse bonus when the goal is reached | Goal success is tracked separately from queue completion |
| Heading | Reward useful forward motion toward the goal | Gated by heading alignment and meaningful forward speed |
| Time | Penalize unnecessary episode length | Encourages efficiency without dominating navigation reward |
| Proximity | Penalize sustained closeness to obstacles | Uses a scan percentile and a short counter window instead of reacting to a single noisy range cell |
| Collision | Penalize physical contact | Contact detection is separated from wheel contacts so wheel-ground interaction is not treated as collision |
| Stuck | Penalize low movement over a window | Uses accumulated movement over a sliding window rather than one-step velocity |
| Stall | Penalize low forward speed when far from goal and clear of obstacles | Uses an EMA of forward velocity and gates the penalty by obstacle clearance and distance to goal |
| Orbit | Penalize turning without useful progress | Uses EMA-smoothed angular motion and progress to detect circling behavior |
| Reverse | Penalize unnecessary reverse motion | Scaled by distance, heading, and obstacle clearance, so reversing is penalized more when forward space is clear |
| Reverse risk | Penalize reverse motion associated with collision | Connects unsafe reverse behavior to contact outcomes |
| Reverse persist | Penalize sustained reverse behavior | Uses EMA over reverse flags to penalize persistent backing up rather than brief corrective motion |
| Delta command | Penalize command jitter | Smooths the velocity command sent to the low-level controller |

### 3.6 Termination

| Reason | Meaning |
| --- | --- |
| Timeout | Episode reached the active time limit |
| Stuck | Robot did not move enough over the stuck window |
| Goal queue exhausted | Mission completed its queued goals |
| Collision | Collision exceeded configured contact threshold |

This separation is useful because a rising return alone can hide bad behavior. The termination and reward-term metrics show whether the policy is actually navigating, timing out, colliding, orbiting, stalling, reversing unnecessarily, or abusing action saturation.

### 3.7 Neural Network Architecture

The environment supports both feedforward and recurrent policy variants so the navigation stack can test how much temporal context is needed for dynamic obstacles.

| Policy Variant | Observation | Purpose |
| --- | --- | --- |
| Feedforward MLP, single scan | Current scan and current robot/goal state only | Simple baseline for static or mostly stationary scenes |
| Feedforward MLP, temporal scan stack | Short history of scan frames plus current robot/goal state | Lets the policy infer obstacle motion from recent observation history |
| Recurrent policy, single scan | Current scan with recurrent hidden state | Tests whether memory in the network can replace explicit scan stacking |

This matters because early dynamic-obstacle experiments showed that a policy seeing only the current observation can react to obstacle position but not reliably infer obstacle velocity or intent. The project therefore keeps two migration paths open: stack temporal scan observations for a feedforward policy, or keep the observation compact and give the policy memory through an RNN/GRU-style actor.

The Carter expert can still be useful even when it is not the final deployed policy. Its rollouts provide a behavior-cloning warm start for the GSLAM robot policy, while later training stages can migrate the observation encoder and policy architecture toward temporal stacking or recurrence before real-robot deployment.

---

## 4. Observability And Evaluation

Observability is designed into the environment rather than added only after training. The live Qt app is used first to confirm that the environment is correct at the per-step level: camera frames are valid, scan encoding matches the visible geometry, goal observations point in the expected direction, action saturation is understandable, and collision/stuck/success flags are firing for the right reasons. Once the environment is stable, TensorBoard is used for long-horizon training evaluation across thousands of vectorized episodes.

### 4.1 Qt Observe App

The Qt observe app is an immediate correctness inspection tool. It is most useful before trusting a long PPO run because it exposes whether the signals seen by the policy match what the designer thinks the environment is producing.

| Panel / Signal | Purpose |
| --- | --- |
| Scan image | Inspect the encoded obstacle observation used by the policy |
| Depth image | Verify that raw depth data agrees with scan encoding |
| RGB image | Inspect camera stream when enabled |
| Reward bars | See per-term reward contribution live instead of only total reward |
| Goal metrics | Verify goal distance, goal tolerance, progress, and bearing |
| Control metrics | Compare raw action, policy command, applied command, command delta, and saturation flag |
| Robot state | Inspect XY position and yaw in the environment frame |
| Safety flags | Confirm collision, stuck, and success logic |
| Teleoperation | Manually probe dynamics, observation quality, and termination behavior |

### 4.2 TensorBoard Training Metrics

TensorBoard is the long-running training observability layer. It answers questions that the Qt app cannot: whether curriculum promotion is happening, whether terminations shift from collision/stuck to goal-queue completion, whether reward terms stay balanced, whether PPO losses remain stable, and whether the action distribution becomes saturated or jittery.

| Metric Group | Metrics |
| --- | --- |
| Episode metrics | Episode length in steps and seconds, episode success rate, goals reached per episode |
| Curriculum metrics | Current curriculum level, mean assigned curriculum level, level success rate |
| Reward episode sums | Progress, heading, proximity, goal, collision, stuck, stall, orbit, reverse terms, raw overflow, delta command, total reward |
| Termination fractions | Timeout, collision, stuck, goal queue exhausted, stuck near goal |
| Control metrics | Raw action mean, applied action mean, command delta mean, raw overflow fraction |
| PPO diagnostics | Value loss, surrogate loss, entropy, approximate KL |
| Rollout reward-step diagnostics | Mean step-level reward terms during rollout collection |

This metric layout makes the environment easier to iterate on because policy learning, task success, reward health, and control health are visible in the same training run. For example, a success-rate increase paired with high raw-overflow fraction suggests a different issue than a success-rate plateau paired with rising stuck-near-goal termination.

---

## 5. Policy Transfer and Sim2Real

### 5.1 Behavior Cloning Warm Start

The BC stage collects observations and actions from the Carter expert and puts them through Quality Control stage. The dataset stores policy observations, raw actions, canonical actions, policy commands, done flags, episode ids, and failure/success flags. Carter expert rollouts provide supervised action targets so the turtle/GSLAM policy starts from useful navigation behavior before PPO adaptation.

### 5.2 Domain Randomization And Sim-To-Real Calibration

The GSLAM robot controller supports domain randomization over physical parameters, control mismatch, command latency, sensor latency, and scan noise.

| Randomization Category | Parameters |
| --- | --- |
| Physical | Mass scale, wheel friction scale, wheel slip, wheel radius scale, track width scale |
| Command path | Command latency, linear/angular scale, linear/angular bias, first-order control time constant |
| Command noise | Linear/angular noise std with deadbands |
| Sensor path | Sensor latency, scan dropout probability, range noise, range bias, yaw bias |

The final training stage continues PPO on the GSLAM robot with domain randomization enabled. This turns the warm-started robot policy into a robustness-focused policy instead of only a nominal-simulation policy.
