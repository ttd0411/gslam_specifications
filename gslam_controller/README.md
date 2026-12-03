# GSLAM Controller Firmware

---

## 1. Overview

`gslam_controller` provides the differential-drive model and low-level wheel-control boundary used by the GSLAM robot. The communication between jetson and the controller is the command model: Jetson sends body-frame velocity, the MCU converts it to wheel targets, estimates wheel speed from encoders, applies feedforward + PI feedback control, and returns telemetry that can be used for tuning and sim-to-real calibration.

### Features

- Differential-drive kinematic model for body velocity, wheel targets, wheel-speed feedback, and odometry.
- Feedforward + PI wheel dynamics: static friction term `kS`, velocity gain `kV`, proportional gain `kP`, integral gain `kI`, integral clamp, and reset behavior.
- Tuning workflow based on direct-PWM sweeps, feedforward validation, PI tuning, and telemetry plots.
- UART packet contract between Jetson and MCU with motion commands, direct-PWM debug commands, motion telemetry, metrics, and control-debug telemetry.
- Embedded engineering features that support system reliability: UART DMA queuing, BSP hardware boundary, software timers, command timeout, CRC validation, and dropped-frame counters.

---

## 2. Firmware Architecture

![Firmware Architecture Diagram](../assets/mcu_arch.jpg)

The firmware keeps generated code, board support, application orchestration, and control logic separate. This matters because STM32 projects can become fragile if business logic is scattered inside CubeMX-generated files. Here, the generated layer initializes hardware, the BSP owns direct peripheral access, and the application/control layers own robot behavior.

---

## 3. Control Implementation

The firmware control path starts from a body-frame velocity command, converts it to wheel targets, estimates wheel speed from encoder counts, then applies feedforward + PI control to produce signed motor duty. Telemetry returns both the commanded and measured state so the Jetson and tuning tools can inspect whether the low-level controller is tracking the requested motion.

### 3.1 Encoder And Wheel-Speed Model

The controller treats encoder ticks as the measured wheel-speed signal. For each control step:

$$
m_{\mathrm{count}} = \frac{2 \pi r}{N}
$$

$$
v_{\mathrm{measured}} =
\frac{\Delta c \cdot s_{\mathrm{encoder}} \cdot m_{\mathrm{count}}}{\Delta t}
$$

where \(r\) is wheel radius, \(N\) is encoder counts per wheel revolution after quadrature scaling, \(\Delta c\) is the encoder-count delta, \(s_{\mathrm{encoder}}\) is the sign correction, and \(\Delta t\) is the controller period.

### 3.2 Differential-Drive Conversion

The drive controller maps body velocity to left and right wheel targets:

$$
v_{\mathrm{left}} = v - \frac{1}{2} L \omega
$$

$$
v_{\mathrm{right}} = v + \frac{1}{2} L \omega
$$

where \(v\) is linear velocity, \(\omega\) is angular velocity, and \(L\) is track width.

This conversion is the boundary between high-level navigation and low-level wheel control. ROS 2 and the policy reason in body velocity, while the MCU controls each wheel independently.

### 3.3 Wheel Velocity Controller

The wheel controller follows this feedforward + PI tuning model:

$$
u = k_S \operatorname{sign}(v_{\mathrm{target}}) + k_V v_{\mathrm{target}} + k_P e + k_I I
$$

$$
e = v_{\mathrm{target}} - v_{\mathrm{measured}}
$$

$$
I = \operatorname{clamp}(I + e\Delta t,\ -I_{\max},\ I_{\max})
$$

where \(u\) is normalized signed duty in \([-1, 1]\).

| Term | Role |
| --- | --- |
| Static friction term `kS` | Adds a minimum signed duty to overcome motor deadband and stiction when a nonzero target is requested |
| Velocity feedforward `kV` | Converts target wheel speed into the approximate duty needed for steady motion |
| Proportional feedback `kP` | Reacts immediately to target-vs-measured velocity error |
| Integral feedback `kI` | Accumulates residual error so the wheel can remove steady-state bias from load, battery, or friction mismatch |
| Integral clamp | Prevents windup |
| Reset on stop/sign change | Avoids stale integral state across direction changes |

The feedforward terms make the first control output physically meaningful before feedback has accumulated. `kS` handles the startup deadband, while `kV` gives the approximate duty slope for wheel speed. The PI terms then correct mismatch: `kP` reduces immediate tracking error and `kI` removes persistent bias. This makes the MCU useful for both deployment and tuning because telemetry can show whether the robot has a real feedback loop rather than open-loop PWM commands.

### 3.4 Supported command Modes

| Mode | Purpose |
| --- | --- |
| Velocity mode | Normal runtime path. Jetson sends body-frame linear/angular velocity; MCU controls wheel speeds. |
| Direct PWM mode | Debug/tuning path. Host can command signed PWM duty directly to test wiring, polarity, and motor response. |
| Safe stop | Triggered when command stream times out or command is invalid. Motor output is disabled or driven to zero safely. |

---

## 4. UART Protocol And Frame Integrity

The UART link is the contract between `gslam_onboard` and `gslam_controller`.

| Direction | Data |
| --- | --- |
| Jetson to MCU | Velocity command, direct PWM command, debug/control mode fields |
| MCU to Jetson | Wheel speeds, odometry pose, commanded velocity, applied duty, controller metrics, battery/fault/protocol counters |

All frames use a binary envelope with sync bytes, version/type fields, payload length, payload, and CRC validation. This is important because the controller is safety-critical: malformed bytes should increment counters and be rejected rather than interpreted as motor commands.

For a byte stream \(b_0, b_1, \ldots, b_{n-1}\), the CRC field stores:

$$
\mathrm{CRC} = \operatorname{CRC}_{16}(b_0, b_1, \ldots, b_{n-1})
$$

The receiver recomputes the checksum over the received header and payload:

$$
\mathrm{valid} =
\left(
\operatorname{CRC}_{16}(\mathrm{header} \parallel \mathrm{payload})
= \mathrm{crc}_{\mathrm{frame}}
\right)
$$

Only valid frames are passed to command handling. Invalid sync, length, type, or CRC increments protocol counters and leaves the previous safe command state unchanged. This keeps noise, partial DMA reads, or corrupted serial bytes from becoming motor output.

---

## 5. Evaluation & Testing

| Test | Pass Signal |
| --- | --- |
| Motor polarity test | Positive command moves both wheels in forward robot direction |
| Encoder polarity test | Positive wheel motion produces positive measured speed |
| Velocity step test | Measured wheel speed tracks target without excessive overshoot |
| Command timeout test | Motors stop when Jetson command stream is interrupted |
| UART corruption test | Bad CRC frames are rejected and counters increase |
| Odometry distance test | Integrated distance roughly matches measured ground distance |
| ROS bridge test | `gslam_onboard` receives telemetry and can command velocity through UART |
