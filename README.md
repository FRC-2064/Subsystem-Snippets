# FRC 2064 Subsystem Snippets

Reusable, copy-into-season FRC mechanism and robot-architecture snippets for **WPILib 2027** (SystemCore, Java 25, Commands v3, OpModes), **AdvantageKit**, and **CTRE Phoenix 6** (Kraken X60/X44 with FOC).

Every mechanism owns its own goal, runs an explicit state machine (faults, homing, jams, SysId), uses WPILib units throughout, simulates via physics models running the real TalonFX/CANrange/PhotonVision control loops, and logs everything cleanly to AdvantageKit for AdvantageScope and Replay Watch.

## Platform & Vendordeps

| Component | Version |
|---|---|
| WPILib / GradleRIO | `2027.0.0-alpha-8` (Java 25, SystemCore) |
| Commands v3 | Bundled (`CommandsV3.json`) |
| AdvantageKit | `27.0.0-alpha-7` (`AdvantageKit.json`) |
| CTRE Phoenix 6 | `26.70.0-alpha-2` (Pro FOC, FusedCANcoder, Swerve, CANrange, CANdle) |
| LimelightLib 2 | `2.0.0-beta9-alpha7` (`LimelightLib-alpha7.json`) |
| PhotonLib | `dev-v2027.0.0-alpha-2-90-g36248706` (`photonlib.json` + `CameraServer.json` + `AprilTag.json`) |
| ChoreoLib | `2027.0.0-alpha-3` (`ChoreoLib2027Alpha.json`) |

## Snippet Catalog

### Core & Drive
* **`subsystems/drive/`** — CTRE Phoenix 6 swerve drivetrain as a Commands v3 `Mechanism`, with WPILib→CTRE timestamp conversion for vision fusion, field-centric teleop driving, X-lock brake, and translation/steer/rotation SysId.
* **`subsystems/vision/`** — Multi-camera AprilTag localization & targeting unifying **Limelight 4** (`VisionIOLimelight` via LimelightLib 2: NWU 3D pose, disabled IMU seeding + thermal throttling, enabled 1 kHz IMU assist, atomic queue draining) and **Luma / PhotonVision** (`VisionIOPhotonVision`: multi-tag → gyro-constrained PnP-distance-trig → single-tag fallback), plus `VisionIOPhotonVisionSim` for all cameras in sim. `Vision` centralizes rejection gates, continuous `dist² / tagCount` std devs, disconnect alerts, and AdvantageKit logging. `VisionCommands` provides odometry seeding, field-pose & visual-servo tag aiming, fixed-shooter shoot-on-the-move aim, tag standoff approach, and 2025 Reefscape-style tag-relative lineups.
* **`auto/`** — Pure Commands v3 `ChoreoFollower` loading real Choreo v3 `.traj` files from `src/main/deploy/choreo/`, with automatic alliance flipping, X/Y/heading feedback, per-module wheel force feedforwards, coroutine event markers, and seamless handoff into `VisionCommands.alignToTagPose`.

### Single Mechanisms
* **`subsystems/elevator/`** — 2025 Reefscape-style dual-Kraken elevator (`Elevator_Static` kG, current-based homing, jam detection, `ElevatorSim`).
* **`subsystems/arm/`** — 2024 Crescendo-style single-jointed arm (`FusedCANcoder`, `Arm_Cosine` kG, `SingleJointedArmSim`).
* **`subsystems/doublearm/`** — 2023 Charged Up-style 2-DOF shoulder+elbow arm with IK (`DoubleArmKinematics`), coupled gravity feedforward (`DoubleArmDynamics`), and custom 2-link RK4 sim.
* **`subsystems/rotatingintake/`** — 2024 Crescendo-style ground intake (`IntakePivot` supporting slapdown or four-bar geometry + stall-detecting `IntakeRollers`).
* **`subsystems/extensionintake/`** — 2026 REBUILT-style rack-and-pinion extension intake with current-based homing + `IntakeRollers`.
* **`subsystems/shooter/`** — Dual-Kraken `Flywheel` (with shot-dip `RECOVERING` detection), `FusedCANcoder` `Hood`, and interpolating `ShotMap` (speed, hood angle, time of flight).
* **`subsystems/turret/`** — Wrap-solving `Turret` supporting both `DUAL_CANCODER_CRT` (Chinese Remainder Theorem absolute seeding via `lib/CrtSolver`) and `SINGLE_CANCODER` (`FusedCANcoder`), plus yaw-rate feedforward.
* **`subsystems/indexer/`** — 2026 REBUILT-style spindexer + dual-Kraken kicker with reverse-clear state.
* **`subsystems/climber/`** — Dual-Kraken winch/telescoping climber with two Phoenix gain slots (unloaded deploy vs. loaded climb), optional PWM ratchet servo release sequencing, current-based homing, and SysId.

### Compound Mechanisms, Sensors & Feedback
* **`turretshooter/`** — 2026 REBUILT shoot-on-the-move coordinator (`AimSolver` + `TurretShooter`) driving turret, flywheel, hood, and indexer around one virtual-target solution per loop.
* **`subsystems/pivotelevator/`** — 2025 Reefscape-style pivoting telescoping elevator + wrist with coupled dynamics (`PivotElevatorDynamics`), extension envelope clamping, and `RETRACTING → SWINGING → EXTENDING` safe-swing sequencing.
* **`subsystems/canrange/`** — Phoenix 6 `CANrange` Time-of-Flight game-piece / proximity sensor with hardware hysteresis, narrow FOV config, software debounce, Commands v3 `Trigger`, and `CANrangeSimState`.
* **`subsystems/leds/`** — State-driven Phoenix 6 `CANdle` LED controller (`Leds`) that evaluates live robot status suppliers in priority order (faults → vision offline → climb → shooter ready → aiming → game piece → intaking → alliance status) and sends requests only on pattern transitions.
* **`superstructure/`** — Example `DesiredState → State` coordinator wiring intake, rollers, and `TurretShooter`.

### Shared Library (`lib/`)
* `PhoenixUtil` — Config apply with retry and error reporting (`TalonFX`, `CANcoder`, `CANrange`, `CANdle`).
* `SysIdRoutine` — Commands v3 quasistatic/dynamic SysId helper with safety-limit stops.
* `StallDetector` — Debounced current + low-velocity stall detection for homing, jams, and game pieces.
* `CrtSolver` — Dual-encoder Chinese Remainder Theorem absolute angle solver.
* `AllianceFlip` — Rotational-symmetry field coordinate flipping for the red alliance.
* `Mechanism2dCompat` — AdvantageKit 27 alpha-7 ↔ AdvantageScope 27 alpha-6 `LoggedMechanism2d` bridge.

## Copying a Snippet Into a Season Robot

Each package under `subsystems/` (plus `auto/` and `turretshooter/`) is self-contained aside from `frc.robot.lib` and `frc.robot.Constants`:

1. Copy the desired package folder (e.g., `subsystems/vision/`) plus any helpers it uses from `lib/`.
2. Copy the required `vendordeps/*.json` files.
3. Update the package's `*Constants.java` file — all gains, gear ratios, masses, CAN IDs, camera transforms, and shot-map entries are clearly marked placeholders to measure on your robot.
4. Construct the subsystem in `Robot.java` with the `REAL` / `SIM` / `REPLAY` IO switch.

## Running, Simulating & Replaying

```bash
# Format (Spotless), compile, and package
./gradlew build

# Headless simulation (connects to Driver Station & publishes NT4 for AdvantageScope)
./gradlew run

# Simulation with WPILib Sim GUI (keyboard joysticks)
./gradlew run -PsimGui

# AdvantageKit log replay
./gradlew run -Preplay
./gradlew replayWatch
```

### Included OpModes
* **Teleop:** `Default Teleop` (all mechanisms on one controller), `Vision Demo` (all aiming, standoff, and 2025 Reefscape lineup commands).
* **Autonomous:** `Default Auto`, `Choreo: Intake & Shoot`, `Choreo + Vision Lineup`.
* **Utility (SysId):** One `@Utility` OpMode per mechanism axis under `opmodes/sysid/`.

## CAN ID Map (Sim-Unique Across All Buses)

Phoenix simulation merges all CAN buses onto one virtual bus, so every device ID in this repository is globally unique per device type:

| Subsystem | Bus | TalonFX IDs | Sensor / Other IDs |
|---|---|---|---|
| Drive (2026 Swerve) | `Comp` | 12–15, 22–25 | CANcoders 2–5, Pigeon2 60 |
| Elevator | `canivore` | 10, 11 | — |
| Arm | `canivore` | 17 | CANcoder 16 |
| Double Arm | `canivore` | 19, 20 | CANcoders 21, 23 |
| Rotating Intake | `canivore` | 27, 28 | CANcoder 26 |
| Extension Intake | `canivore` | 30, 31 | — |
| Shooter (Flywheel + Hood) | `canivore` | 35, 36, 37 | CANcoder 38 |
| Turret | `canivore` | 40 | CANcoders 41, 42 |
| Pivot Elevator | `canivore` | 45, 46, 48, 49, 50 | CANcoders 47, 51 |
| Indexer | `canivore` | 52, 53, 54 | — |
| Climber | `canivore` | 55, 56 | PWM 0 (ratchet servo) |
| Game Piece Sensor | `canivore` | — | CANrange 57 |
| LEDs | `canivore` | — | CANdle 58 |

## Design Docs

Historical architecture specs and implementation plans live in `docs/superpowers/`.
