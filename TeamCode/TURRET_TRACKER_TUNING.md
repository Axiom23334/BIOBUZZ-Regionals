# Turret Tracker: Math, Limit Tuning & Control Guide

This document outlines the control architecture, mathematical models, limit calibration, and live tuning procedures for the **Turret Tracker** in [`TurretTracker.java`](src/main/java/org/firstinspires/ftc/teamcode/subsystems/TurretTracker.java).

---

## 1. Overview & Control Architecture

1. **Vision as Primary Closed-Loop Driver**: Whenever an AprilTag cluster is in view, the horizontal pixel error drives the turret via closed-loop PD control.
2. **Motor Velocity Damping**: Rather than differentiating noisy, low-frequency camera frames, damping acts directly on the motor encoder velocity (`turretMotor.getVelocity() ticks/s`), completely eliminating oscillations.
3. **Pinpoint Target Lock on Vision Loss**:
   - While vision is active, the turret continuously calculates and low-pass filters the target's world heading via the GoBilda Pinpoint IMU:
     $$\theta_{\text{target\_world}} = \text{normalize}\left(\theta_{\text{bot}} + \theta_{\text{turret\_rel}} + \Delta\theta_{\text{vision}}\right)$$
   - When tags leave the camera field of view, the tracker transitions to `PINPOINT_HOLD` mode, using the IMU to maintain target orientation as the chassis maneuvers.
4. **Instantaneous Gyro Counter-Rotation**: Real-time chassis yaw rate feedforward counter-rotates the turret at the exact rotational speed of the drivetrain.

---

## 2. Start Position & Encoder Limits Calibration

### Physical System Geometry & Encoder Resolution
- **Gear Ratio / Scaling**: `TICKS_PER_DEGREE = 2.5` ticks/degree ($900\text{ ticks}$ for a full $360^\circ$ revolution).
- **Physical Range**: $\pm 180^\circ$ sweep from dead-center forward ($\pm 450.0\text{ ticks}$).

### Calibration Procedure

```
    [ Center Turret Mechanically ] ──► [ Power Cycle / Init Robot ]
                 │
                 ▼
    [ Verify Zero in TurretOpMode ] ──► [ Rotate to Physical Limit ]
                 │
                 ▼
    [ Note Encoder Ticks (+/-) ] ──► [ Set TURRET_LIMIT_TICKS in Dashboard ]
```

1. **Mechanical Centering at Startup**:
   - Power on the robot with the turret facing straight forward along the robot's centerline.
   - At initialization, the motor encoder reads `0` ticks.
2. **Tuning `TURRET_ENCODER_OFFSET_TICKS`**:
   - If the robot must start with the turret facing off-center (or if it was zeroed while slightly rotated), set `TURRET_ENCODER_OFFSET_TICKS` to the tick count corresponding to straight forward.
   - Example: If the turret is initialized rotated $+25\text{ ticks}$ ($+10^\circ$), set `TURRET_ENCODER_OFFSET_TICKS = 25.0`. All software calculations evaluate relative to `(getCurrentPosition() - TURRET_ENCODER_OFFSET_TICKS)`.
3. **Finding Physical Soft Limits (`TURRET_LIMIT_TICKS`)**:
   - Run [`TurretOnlyOpMode`](src/main/java/org/firstinspires/ftc/teamcode/teleop/TurretOnlyOpMode.java).
   - Manually nudge the turret using the joystick to the maximum safe left rotation before wires stretch or mechanical stops engage. Note `Turret Pos Ticks` (e.g. `+450`).
   - Nudge the turret to the maximum safe right rotation (e.g. `-450`).
   - Set `TURRET_LIMIT_TICKS` to the lower of the two absolute limits. Software clamps motor power to `0` whenever `currentTicks >= TURRET_LIMIT_TICKS && power > 0` or `currentTicks <= -TURRET_LIMIT_TICKS && power < 0`.

---

## 3. Control Loop Math

### 3.1 Vision PD Loop
When an AprilTag cluster is detected (`pixelErrorX != -99999`):
$$e_{\text{adjusted}} = (320 - X_{\text{centre}}) + \Delta_{\text{aim\_offset}}$$
$$e_{\text{filtered}}(t) = \alpha \cdot e_{\text{filtered}}(t - \Delta t) + (1 - \alpha) \cdot e_{\text{adjusted}}(t)$$
$$u_{\text{vision}} = \left(K_{p,\text{vision}} \cdot e_{\text{filtered}}\right) - \left(K_{d,\text{vision}} \cdot v_{\text{motor}}\right)$$
- If $|e_{\text{filtered}}| \le \text{DEAD\_BAND\_PIXELS}$, $u_{\text{vision}} = 0$.
- If $|u_{\text{vision}}| < \text{MIN\_MOVE\_POWER}$ and moving, power is boosted to $\text{sign}(u) \cdot \text{MIN\_MOVE\_POWER}$ to overcome static friction.

### 3.2 Pinpoint Target Lock Hold
When vision drops (`pixelErrorX == -99999`):
$$\theta_{\text{desired\_deg}} = \text{normalize}\left(\theta_{\text{target\_world}} - \theta_{\text{bot}}\right)$$
$$\text{desiredTicks} = \text{clamp}\left(\theta_{\text{desired\_deg}} \times \text{TICKS\_PER\_DEGREE}, \; -\text{LIMIT}, \; \text{LIMIT}\right)$$
$$e_{\text{hold}} = \text{desiredTicks} - (\text{currentTicks} - \text{OFFSET})$$
$$u_{\text{hold}} = \left(K_{p,\text{hold}} \cdot e_{\text{hold}}\right) - \left(K_{d,\text{hold}} \cdot v_{\text{motor}}\right) + u_{\text{gyro\_ff}}$$

### 3.3 Dynamic Gyro Counter-Rotation
$$u_{\text{gyro\_ff}} = -\omega_{\text{bot\_yaw}} \times \left(\frac{\text{TICKS\_PER\_DEGREE}}{1000}\right) \times K_{p,\text{gyro\_ff}}$$

---

## 4. Live Dashboard Tuning Parameters (`@Config`)

Open FTC Dashboard at `http://192.168.43.1:8080/dash` and locate `TurretTracker`:

| Parameter | Default | Effect | How to Tune |
| :--- | :--- | :--- | :--- |
| `KP_VISION` | `-0.0025` | Vision tracking speed | If tracking is slow/laggy, increase magnitude (e.g. `-0.0030`). If it oscillates across target center, reduce magnitude (e.g. `-0.0018`). |
| `KD_VISION` | `0.00015` | Velocity damping | Increase by `+0.00005` steps if turret overshoots when snapping onto target. |
| `MIN_MOVE_POWER` | `0.10` | Static friction compensation | Increase (e.g. `0.12`–`0.14`) if motor stalls on tiny errors ($< 5\text{ px}$). Decrease if it chatters inside the deadband. |
| `TURRET_AIM_OFFSET_PIXELS` | `0.0` | Horizontal aim bias | If balls land right of goal, enter positive values (`+5` to `+15`). If left, enter negative (`-5` to `-15`). |
| `TURRET_LIMIT_TICKS` | `450.0` | Physical range limit | Set to safe max travel ticks ($\pm 180^\circ$ at $2.5\text{ ticks/deg}$). |
| `TURRET_ENCODER_OFFSET_TICKS` | `0.0` | Startup zero point | Offsets physical starting angle without mechanical recalibration. |
| `KP_FEEDFORWARD_GYRO` | `1.0` | Spin counter-rotation | Increase if turret drifts when the bot spins; reduce if it over-rotates. |
| `KP_HOLD` | `0.0025` | Target lock after vision loss | Higher = stiffer position holding when AprilTags are occluded. |
| `KD_HOLD` | `0.00010` | Hold velocity damping | Damps oscillations when holding target lock. |

---

## 5. Dedicated Test OpModes

- **[`TurretOnlyOpMode.java`](src/main/java/org/firstinspires/ftc/teamcode/teleop/TurretOnlyOpMode.java)**:
  - Isolate the turret from all drivetrain/shooter mechanisms.
  - Test auto-tracking vs manual joystick control (`Left Bumper` toggles auto/manual).
  - Press `Button X` to instantly zero encoders at the current position.
- **[`NationalsTeleopBlue.java`](src/main/java/org/firstinspires/ftc/teamcode/teleop/NationalsTeleopBlue.java)**: Pre-configured for Blue Alliance (Audience tags 38–41, Scoring tags 42–45).
- **[`NationalsTeleopRed.java`](src/main/java/org/firstinspires/ftc/teamcode/teleop/NationalsTeleopRed.java)**: Pre-configured for Red Alliance (Scoring tags 30–33, Audience tags 34–37).
