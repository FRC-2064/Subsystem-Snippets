# Subsystem Snippets — Phase 1 Design

**Date:** 2026-11-01
**Status:** Implemented (see root `README.md` for current catalog including Vision, Auto, Climber, CANrange, and LEDs)
**Scope:** Phase 1 (basic mechanism snippets). Phase 2 (compound mechanisms) gets its own spec.

## Goal

A library of reusable, copy-into-season mechanism snippets for FRC 2064, built on
AdvantageKit + WPILib Commands v3, driven by explicit state machines, using WPILib units
types throughout, Krakens (TalonFX) with FOC everywhere, forward/backward SysId on every
mechanism, and per-subsystem constants files. Each snippet uses a real past game as its
example so goals read naturally.

The structure keeps the idea of the 2026 competition code (`FRC-2064/2026_comp`): a
`Superstructure` with a `DesiredState → State` machine coordinating mechanisms. What changes
is the mechanisms themselves: instead of thin setters whose default command re-applies a
stored value every loop, each mechanism owns its goal, runs its own state machine, and only
talks to the motor controller when something changes.

## Non-goals (Phase 1)

- No new unit tests. Testing will be its own effort later.
- No compound mechanisms (turret shooter as one aiming unit, pivoting elevator) — Phase 2.
- No drivetrain, vision, or game-specific shot calculation.
- No YAMS or other mechanism-abstraction libraries.
- No TorqueCurrentFOC path; everything is VoltageFOC.

## Platform

| Component | Version |
|---|---|
| WPILib / GradleRIO | `2027.0.0-alpha-8` (`org.wpilib.GradleRIO` plugin) |
| Java | 25 |
| Commands v3 | WPILib-bundled vendordep (`CommandsV3.json`) |
| AdvantageKit | `27.0.0-alpha-7` (`AdvantageKit.json` vendordep + `akit-autolog` annotation processor) |
| Phoenix 6 | `26.70.0-alpha-2` (Phoenix Pro features: FOC, FusedCANcoder) |

Compatibility per the WPILib SystemcoreTesting table (Phoenix `26.70.0-alpha-2` and
AdvantageKit `27.0.0-alpha-5..7` support WPILib alpha-7/8).

Build changes, based on AdvantageKit's official `v27.0.0-alpha-7` skeleton template:

- `build.gradle` / `settings.gradle` replaced with the 2027 template versions (Systemcore
  deploy target, Java 25, `replayWatch` task, akit-autolog processor). Package stays
  `frc.robot`.
- Add `vendordeps/AdvantageKit.json` and `vendordeps/Phoenix6-26.70.0-alpha-2.json`.
- Fix imports to the 2027 `org.wpilib.*` packages; `CommandScheduler` → `Scheduler.getDefault().run()`.
- Existing `RobotSimulationTest` gets import fixes only, so `./gradlew build` passes.
- Keep the existing OpMode structure (`DefaultTeleopOpMode`, `DefaultAutoOpMode`).

## Package layout

```
frc/robot/
  Constants.java          robot-wide only: Mode, CAN bus names, loop period, TUNING_MODE
  Robot.java, Main.java
  lib/
    PhoenixUtil.java      config apply with retry; signal registration + batched refresh
    SysIdRoutine.java     Commands v3 port of SysIdRoutine (quasistatic/dynamic, fwd/rev)
    CrtSolver.java        dual-encoder Chinese Remainder Theorem absolute angle
    StallDetector.java    debounced current + velocity stall detection
  subsystems/
    elevator/             Elevator, ElevatorIO, ElevatorIOTalonFX, ElevatorIOSim, ElevatorConstants
    arm/                  Arm, ArmIO, ArmIOTalonFX, ArmIOSim, ArmConstants
    doublearm/            DoubleArm, DoubleArmIO, DoubleArmIOTalonFX, DoubleArmIOSim,
                          DoubleArmConstants, DoubleArmKinematics, DoubleArmDynamics
    rotatingintake/       IntakePivot (+IO/IOTalonFX/IOSim), IntakeRollers (+IO/IOTalonFX/IOSim),
                          RotatingIntakeConstants
    extensionintake/      IntakeExtension (+IO/IOTalonFX/IOSim), IntakeRollers (+IO/IOTalonFX/IOSim),
                          ExtensionIntakeConstants
    shooter/              Flywheel (+IO/IOTalonFX/IOSim), Hood (+IO/IOTalonFX/IOSim),
                          ShotMap, ShooterConstants
    turret/               Turret, TurretIO, TurretIOTalonFX, TurretIOSim, TurretConstants
  superstructure/
    Superstructure.java   2026-style DesiredState → State example
  opmodes/                existing teleop/auto OpModes, wired to the example superstructure
```

Each subsystem package is self-contained apart from `frc.robot.lib` and `frc.robot.Constants`.
Copying a snippet into a season robot means copying its package plus `lib/`. Each intake
package has its own `IntakeRollers` (with its own IO, sim, and constants) so each intake
snippet stands alone; the two copies may diverge per game.

## Common subsystem anatomy

Described with the Elevator; every mechanism follows the same shape.

### Constants (`ElevatorConstants`)

Everything a team tunes lives here, typed with WPILib units wherever a unit exists:
CAN IDs and bus, inversions, gear ratio, drum radius (`Distance`), soft limits (`Distance`),
current limits (`Current`), Motion Magic cruise/accel/jerk (`LinearVelocity` etc.), gains
(kS/kV/kA/kG/kP/kD as `double`, since Phoenix slot gains are unitless), tolerances,
homing voltage/current/velocity thresholds, jam timeout (`Time`), SysId ramp rate / step
voltage / timeout, sim parameters (`Mass`, `MomentOfInertia`), and signal update rates
(`Frequency`). The `Goal` enum's setpoints also live in the subsystem file but reference
constants.

### IO layer

- `ElevatorIO` — interface with an `@AutoLog` `ElevatorIOInputs` class. Fields use units types:
  `boolean leaderConnected, followerConnected`, `Distance position`, `LinearVelocity velocity`,
  `Voltage appliedVoltage`, `Current statorCurrent, supplyCurrent`, `Temperature temperature`.
  Methods: `updateInputs`, `setPosition(Distance, Voltage feedforward)`, `setVoltage(Voltage)`,
  `stop()`, `resetPosition(Distance)`, `setBrakeMode(boolean)`, `setSoftLimitsEnabled(boolean)`.
  The interface's default no-op implementation is the replay IO.
- `ElevatorIOTalonFX` — real hardware. Applies the full `TalonFXConfiguration` once at
  construction (with retry). Uses `MotionMagicVoltage.withEnableFOC(true)` for position,
  `VoltageOut.withEnableFOC(true)` for SysId/homing, `Follower` (opposed) for the follower.
- `ElevatorIOSim extends ElevatorIOTalonFX` — same control code; in `updateInputs` it reads
  `TalonFXSimState` motor voltage, steps a WPILib physics model (`ElevatorSim`), and writes
  rotor position/velocity back. The onboard Motion Magic loop is therefore exercised in sim.

### Reducing CAN traffic

1. **Control requests are left to Phoenix.** Each IO calls `setControl` with a reused request
   object; Phoenix 6 re-sends the last request in the background at the request's
   `UpdateFreqHz` (100 Hz default), so calling it every loop does not add CAN traffic. A
   `ControlSender` send-on-change wrapper was built and then removed (2026-11-01) to keep the
   snippets simple: its only measurable gains were fewer JNI calls and a send counter.
2. **Status signals** have explicit update frequencies from constants (position/velocity
   fast, current moderate, temperature slow), then `optimizeBusUtilization()` disables
   unused signals. Each IO refreshes its signals with one `BaseStatusSignal.refreshAll()` per loop.
   Fused-CANcoder IOs must keep the CANcoder's position and velocity signals at the fast rate,
   or the bus optimization starves the Talon of remote sensor data.
3. **Config** is applied once at boot.
4. **No command re-applies a value every loop.** Mechanisms own their goal; commands and the
   superstructure only call `setGoal` on changes.

### Mechanism and state machine (`Elevator implements Mechanism`)

- `enum Goal` — named setpoints in units (`STOW(Inches.of(0))`, …) plus `TRACKING`, which
  follows a `Supplier<Distance>` given via `setTrackingSupplier(...)`.
- `enum State` — `HOMING`, `MOVING`, `AT_GOAL`, `JAMMED`, `SYSID`, `FAULT`, `DISABLED`.
- A periodic callback registered with `Scheduler.getDefault().addPeriodic(this::periodic)`:
  1. `io.updateInputs(inputs)`; `Logger.processInputs("Elevator", inputs)`.
  2. Compute the next state:
     - Robot disabled → `DISABLED` (no sends; on re-enable, goal resumes from current goal).
     - Any motor disconnected → `FAULT` (stop once, raise `Alert`); exits when reconnected.
     - Not homed → `HOMING`: drive at homing voltage toward the hardstop until
       `StallDetector` trips, reset position, mark homed.
     - SysId command active → `SYSID` (goal requests ignored, but remembered).
     - Otherwise `MOVING` until within tolerance for a debounce time → `AT_GOAL`.
     - `MOVING` longer than the jam timeout, or stalled away from the goal → `JAMMED`
       (stop, `Alert`); exits when a new goal is requested or `rehome()` runs.
  3. Clamp the goal to soft limits; send the setpoint via the IO (which only sends on change).
  4. Log `Elevator/State`, `Elevator/Goal`, `Elevator/Setpoint`, `Elevator/AtGoal`.
- Public API for the Superstructure: `setGoal(Goal)`, `getGoal()`, `getState()`, `atGoal()`,
  `getPosition()`.
- Commands (thin v3 coroutines requiring the mechanism):
  - `goTo(Goal)` — set goal, `waitUntil(this::atGoal)`, end.
  - `hold(Goal)` — set goal, park until cancelled (for `whileTrue` bindings); restores the
    previous goal on cancel.
  - `rehome()` — force `HOMING`, end when homed.
  - `sysIdQuasistatic(Direction)`, `sysIdDynamic(Direction)`, `sysIdAll()` (all four with pauses).
- No default command. The state machine holds the goal; the mechanism's default is v3 `idle()`.

### SysId

`lib/SysIdRoutine` is a Commands v3 port: given a config (ramp rate `Velocity<VoltageUnit>`,
step `Voltage`, timeout `Time`), a voltage consumer, and a `Mechanism`, it returns quasistatic
and dynamic commands for forward and reverse. It logs `<Name>/SysIdState` through
AdvantageKit (analyzed from the AdvantageKit `.wpilog` in the SysId tool), and takes an
optional `BooleanSupplier` safety stop. Every positional mechanism passes one that ends the
test before the soft limit in the direction of travel. SysId runs with soft limits enabled.

## Mechanisms

### Elevator — 2025 Reefscape

- Goals: `STOW, CORAL_STATION, L1, L2, L3, L4, LOWER_ALGAE, UPPER_ALGAE, PROCESSOR, BARGE`.
- Leader + opposed follower Kraken. `GravityTypeValue.Elevator_Static` kG.
- `Distance` ↔ rotor conversion through gear ratio and drum radius.
- Current-based homing to the bottom hardstop on first enable.
- Sim: `ElevatorSim`.

### Single-jointed arm — 2024 Crescendo (shooter pivot / amp arm)

- Goals: `STOW, INTAKE, SUBWOOFER, PODIUM, AMP, TRAP`, `TRACKING` (angle supplier).
- Kraken + CANcoder as `FusedCANcoder` (absolute at boot, no homing state).
- `GravityTypeValue.Arm_Cosine` kG with `FeedbackRotorOffset`/`MagnetOffset` from constants.
- Sim: `SingleJointedArmSim`; sim CANcoder state is kept consistent with the physics model.

### Double-jointed arm — 2023 Charged Up

- Goals: `STOW, GROUND_CUBE, GROUND_CONE, SUBSTATION, MID_CUBE, MID_CONE, HIGH_CUBE, HIGH_CONE`.
  Each goal is either a joint pair `(shoulder Angle, elbow Angle)` or an end-effector
  `Translation2d` (x, z) resolved by `DoubleArmKinematics` IK (elbow-up/down choice in constants).
- Shoulder and elbow each: Kraken + FusedCANcoder.
- Feedforward: `DoubleArmDynamics` computes per-joint gravity torque from both joint angles
  (link masses, lengths, CoM distances) and converts to voltage via the Kraken `DCMotor` model.
  It is passed as `MotionMagicVoltage.FeedForward`, and only re-sent when it moves beyond the
  deadband. Slot kG is 0 for both joints.
- State machine adds `AT_GOAL` only when both joints are within tolerance.
- Sim: `DoubleArmDynamics` integrates the 2-link equations of motion (custom; WPILib has no
  2-link sim).

### Rotating intake — 2024 Crescendo (ground note intake)

- `IntakePivot` goals: `STOW, DEPLOYED, HANDOFF`. Kraken + FusedCANcoder.
  `PivotType` in constants (`SLAPDOWN` or `FOUR_BAR`) selects the gravity model and sim
  inertia: slapdown uses `Arm_Cosine`; four-bar uses `Arm_Cosine` on the crank angle with its
  own CoM/MOI constants (parallel four-bar assumption, documented in constants).
- `IntakeRollers` goals: `IDLE, INTAKE, EJECT, HOLD`. `VoltageOut` FOC. States `IDLE`,
  `INTAKING`, `HAS_PIECE` (stall current + low velocity, debounced via `StallDetector`),
  `EJECTING`, `FAULT`. Exposes `hasGamePiece()`.
- Sims: `SingleJointedArmSim` for the pivot, `DCMotorSim` for rollers.

### Extension intake — 2026 REBUILT (2064's robot)

- `IntakeExtension` goals: `STOW, INTAKE, AGITATE`. Kraken on a rack and pinion; constants
  give rack gear ratio and pinion pitch diameter, converted to `Distance`.
- Current-based homing to the retracted hardstop (replaces the 2026 code's `setPosition(0)`
  at boot).
- `IntakeRollers` as in the rotating intake.
- Sim: `ElevatorSim` with gravity disabled (horizontal linear mechanism).

### Shooter — 2026 REBUILT

- `Flywheel`: leader + opposed follower, `VelocityVoltage` FOC. Goals `IDLE` (neutral output,
  coast) and `TRACKING` (velocity supplier). States `IDLE`, `SPINUP`, `AT_SPEED`,
  `RECOVERING` (velocity dip below tolerance after being at speed — logged as a shot event),
  `FAULT`. SysId uses `VoltageOut` with no position safety stop and a velocity cap instead.
- `Hood`: positional pivot like the arm, goals `STOW` and `TRACKING`. Kraken + FusedCANcoder.
- `ShotMap`: `InterpolatingTreeMap` keyed on `Distance`, returning a `ShotParameters` record
  (`AngularVelocity flywheelSpeed`, `Angle hoodAngle`). Example points are 2026-style
  placeholders.
- Sims: `FlywheelSim`, `SingleJointedArmSim`.

### Turret — 2026 REBUILT

- Goals: `CENTER`, `TRACKING` (robot-relative `Rotation2d` supplier + yaw-rate feedforward
  supplier).
- Absolute position: `TurretConstants.SENSOR_MODE` selects one of two hardware options. Each
  mode has its own soft limits in constants; the active pair is chosen from the mode.
  - `DUAL_CANCODER_CRT` (the 2026 hardware): two CANcoders on 13T and 14T gears meshed with
    the turret drive gear. `lib/CrtSolver` computes the turret angle from both absolute
    readings at boot (and on `reseed()`), then seeds the Kraken's rotor position. If the two
    encoders disagree beyond a match tolerance, the turret enters `FAULT` with an `Alert`
    rather than guessing. Default limits −10° to 200°. No YAMS.
  - `SINGLE_CANCODER`: one CANcoder geared 1:1 with the turret ring, used as a
    `FusedCANcoder` (absolute at boot, no seeding step). Because one encoder is only unique
    within a single rotation, travel is limited to about 180°; default limits −90° to +90°.
    The `TurretIOTalonFX` constructor builds the matching configuration for the selected mode;
    the `Turret` mechanism and its state machine are identical in both modes.
- Wrap solver: of all equivalent angles for a target (target + k·360°), choose the one
  within the active `[MIN, MAX]` closest to the current position; if none is reachable,
  clamp to the nearer limit and log `Turret/TargetUnreachable`.
- Yaw-rate feedforward via `MotionMagicVoltage.FeedForward` (kV × −robot yaw rate).
- Sim: `DCMotorSim`; sim CANcoder state(s) derived from the simulated turret angle for
  whichever sensor mode is selected.

## Superstructure example — 2026 REBUILT

Same `DesiredState` (`IDLE, INTAKE, SHOOT, OUTTAKE`) → `State` (`IDLING, INTAKING,
SHOOTING_SPINUP, SHOOTING_FEED, OUTTAKING`) pattern as the 2026 code, coordinating the
extension intake, its rollers, flywheel, hood, and turret. Differences from 2026:

- Mechanism goals are set only on a state transition (or when a tracking supplier is
  installed), not every loop.
- "Ready to shoot" uses the mechanisms' `atGoal()` / `AT_SPEED` states.
- Logged through AdvantageKit (`Superstructure/DesiredState`, `Superstructure/State`).
- The teleop OpMode binds buttons to `superstructure.setDesiredState(...)` via v3 triggers.

## CAN IDs (as built)

Elevator 10–11, arm 17 (CANcoder 16), double arm 20/19 (CANcoders 21/23), rotating intake 28
(CANcoder 26) and rollers 27, extension intake 30–31, shooter 35–38, turret 40–42. IDs are unique
across all buses because Phoenix simulation merges buses (see Phase 2).

## Verification (no unit tests)

- `./gradlew build` succeeds (compilation, Spotless, existing test).
- `./gradlew simulateJava` runs headless for a short period without exceptions, and the
  logs show each mechanism homing/settling to its initial goal with `ControlSends` flat
  while idle.
- A JDK 25 is required locally. Installing WPILib 2027 alpha-8 provides one; otherwise a
  portable JDK can be used for verification.

## Risks

- **Alpha APIs.** Commands v3, AdvantageKit 2027, and Phoenix 2027 are alpha and change
  between releases. Exact signatures (e.g. `Mechanism`, OpMode integration with
  `LoggedRobot`, Phoenix sim state) are verified against the pinned versions during
  implementation; deviations are noted in code comments, not papered over.
- **Phoenix periodic sends.** IOs rely on Phoenix's background re-send at `UpdateFreqHz`.
  Requests keep the default (100 Hz); one-shot (`UpdateFreqHz = 0`) is not used.
- **Untuned values.** All gains, IDs, and setpoints are placeholders sized to be plausible
  for each example game, clearly marked in each constants file.

## Phase 2 (separate spec)

1. **Turret shooter** — turret + flywheel + hood as one aiming unit with field-relative aim
   from robot pose, shoot-on-the-move lead compensation, and feed gating.
2. **Pivoting elevator ("elevator on an arm")** — 1323 2025 / 2910 2023 & 2025 style:
   pivot carrying a telescope, two-way coupled feedforward, safe-move sequencing, coupled
   sim, Cartesian goals.
