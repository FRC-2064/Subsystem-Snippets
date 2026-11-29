# Subsystem Snippets — Phase 2 Design

**Date:** 2026-11-01
**Status:** Implemented (superseded/extended with Vision, Choreo Auto, Climber, CANrange, and LEDs — see root `README.md`)
**Builds on:** Phase 1 (`docs/superpowers/specs/2026-11-01-subsystem-snippets-phase1-design.md`),
branch `phase1-subsystem-snippets`. Phase 2 work happens on `phase2-compound-mechanisms`,
branched from Phase 1.

## Goal

Add the compound mechanisms on top of the Phase 1 snippets, using the same conventions
(AdvantageKit IO layers, Commands v3 `Mechanism`s with their own state machines, WPILib units,
Krakens with VoltageFOC, per-snippet constants files, forward/reverse SysId, Phoenix handling
control re-sends):

1. **Drive** — CTRE swerve from 2064's 2026 TunerConstants, as a Commands v3 mechanism.
2. **Indexer** — 2026-style spindexer + kicker, a new basic snippet the turret shooter feeds with.
3. **Turret shooter** — coordinator over the Phase 1 turret, flywheel, and hood plus the indexer,
   with field-relative aiming and shoot-on-the-move.
4. **Pivoting elevator** — 2025 Reefscape pivot + telescope + wrist (2910 2025 style), with
   coupled feedforward, an extension envelope, and retract-before-swing sequencing.

## Non-goals

- No unit tests (same as Phase 1); verification is build + enabled headless sim + jshell spot
  checks that are not committed.
- No vision snippet (Drive exposes `addVisionMeasurement` for a later one).
- No AdvantageKit replay of drive odometry (CTRE odometry thread; logged as outputs).
- No ballistic model; time of flight comes from a measured table.
- No pivoting-elevator "pivot-first / extend-first per goal" ordering (not selected).

## Package layout (new and changed)

```
frc/robot/
  lib/
    AllianceFlip.java             flips field positions for the red alliance (from 2026 utils)
  subsystems/
    drive/       TunerConstants (2026, ported), Drive, DriveConstants
    indexer/     IndexerConstants, IndexerIO, IndexerIOTalonFX, IndexerIOSim, Indexer
    shooter/     ShotMap gains time of flight (changed)
    turret/      Turret exposes isTargetReachable() (changed)
    pivotelevator/
                 PivotElevatorConstants, PivotElevatorKinematics, PivotElevatorDynamics,
                 PivotElevatorIO, PivotElevatorIOTalonFX, PivotElevatorIOSim, PivotElevator
  turretshooter/
    TurretShooterConstants (2026 hub target, turret mount offset, latency), AimSolver, TurretShooter
  superstructure/Superstructure.java      uses TurretShooter + Indexer (changed)
  opmodes/                                  drive + pivot elevator bindings, new SysId OpModes
```

## Drive (`subsystems/drive/`)

- `TunerConstants`: 2064's 2026 generated file ported to 2027 packages. Same IDs, gains, and
  geometry (Kraken drive and steer, Pigeon 2 ID 60, 2 in wheels, 6.03:1 drive, 26.09:1 steer,
  ±10.875 in module positions). It stays on its own CANivore named **"Comp"**; CAN IDs are unique
  per bus on the real robot. Phoenix simulation, however, puts every bus on one simulated bus, so
  snippet IDs avoid the swerve's IDs (arm 17, double-arm elbow 19, intake pivot 28).
- `Drive extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Mechanism`:
  - `Command drive(Supplier<SwerveRequest>)` applies a request every loop.
  - Field-centric teleop request with the 2026 deadbands (10% translation and rotation),
    `brake()` X-lock command.
  - Operator perspective set from the alliance once the Driver Station reports it (2026 logic).
  - `Pose2d getPose()`, `ChassisSpeeds getFieldVelocity()` (robot speeds rotated into the field
    frame), `AngularVelocity getYawRate()`, `addVisionMeasurement(...)` pass-through.
  - Telemetry: CTRE's `registerTelemetry` callback runs on the odometry thread and only stores
    the latest state copy. A periodic callback on the main loop logs pose, module states and
    targets, speeds, and odometry frequency to AdvantageKit as outputs.
  - SysId: translation (`SysIdSwerveTranslation`), steer (`SysIdSwerveSteerGains`), and rotation
    (`SysIdSwerveRotation`, rad/s passed through the volts channel as CTRE does) routines using
    Phase 1's `lib/SysIdRoutine`.
  - Sim: `updateSimState` on a 4 ms `Notifier`, as in 2026.

## Indexer (`subsystems/indexer/`) — 2026 REBUILT

- Spindexer Kraken (ID 52) and kicker leader/follower Krakens (IDs 53, 54) on "canivore",
  VoltageOut with FOC, coast mode.
- Goals: `IDLE`, `FEED`, `EJECT`.
- States: `DISABLED`, `FAULT`, `IDLE`, `FEEDING`, `CLEARING`, `EJECTING`, `SYSID`.
- When the goal leaves `FEED`, the indexer runs `CLEARING` (kicker reversed, spindexer stopped)
  for `CLEAR_TIME`, then `IDLE` — the 2026 `CLEARING_KICKER` behaviour moved into the mechanism.
- SysId: separate spindexer and kicker routines (the other motor stays neutral).
- Sim: two `DCMotorSim`s.

## Turret shooter (`turretshooter/`) — 2026 REBUILT

### AimSolver (pure math)

Inputs: robot `Pose2d`, field-relative `ChassisSpeeds`, target `Translation2d` (already
alliance-flipped), turret mount offset (2026 `ROBOT_CENTER_TO_SHOOTER`: −5.375 in, −1.25 in,
rotated 90°), latency (0.06 s), and the `ShotMap`.

1. Turret field position = robot position + mount offset rotated by heading, plus the turret's
   field velocity × latency.
2. Turret field velocity = robot field velocity + yaw rate × mount offset (tangential term),
   ignored below 0.05 m/s like 2026.
3. Virtual target: start with the real target; repeat `ITERATIONS` (default 10) times:
   distance = |target − turretPos|, tof = shotMap(distance).timeOfFlight,
   virtualTurretPos = turretPos + v·tof. Converged when the distance changes by less than
   `CONVERGENCE_TOLERANCE` (1 cm).
4. Output `AimSolution(Rotation2d turretAngle (robot-relative), Distance distance,
   AngularVelocity flywheelSpeed, Angle hoodAngle, AngularVelocity turretVelocity, Translation2d
   virtualTarget, boolean valid)`. `turretVelocity` is the virtual target's bearing rate minus the
   robot's yaw rate; the turret feeds it forward (Phase 1's −yaw-rate feedforward oscillated when
   the bearing changed from translation).
   Invalid if the distance is outside the shot map's range or the iteration did not converge.

The 2026 table had every time of flight set to 0, which turned the lead off; the new
`ShotMap` example points include placeholder times of flight that must be measured.

### ShotMap change

`ShotParameters` gains `Time timeOfFlight`; `put(Distance, AngularVelocity, Angle, Time)`;
`minDistance()` / `maxDistance()` for range checks.

### TurretShooter coordinator

- Owns Phase 1 `Turret`, `Flywheel`, `Hood` and the new `Indexer`; is itself a `Mechanism` only so
  request commands are exclusive.
- Requests: `IDLE`, `AIM` (track and spin up, no feeding), `SHOOT`.
- States: `IDLE`, `AIMING`, `READY`, `FEEDING`, `NO_SHOT`.
  - `NO_SHOT`: solution invalid or turret target unreachable (`turret.isTargetReachable()`);
    the indexer does not feed.
  - `READY`: turret within `AIM_TOLERANCE` (2°, wrapped error to the solution), hood `atGoal()`,
    flywheel `atSpeed()`. The turret's own 0.5° goal tolerance is for static goals.
  - `FEEDING` is entered only from `READY` while the request is `SHOOT`; it continues while the
    flywheel is `AT_SPEED` or `RECOVERING` (shot dips) and turret/hood stay at goal; it drops back
    to `AIMING` otherwise.
- The turret always tracks (as in 2026). Flywheel and hood go to `TRACKING` for `AIM`/`SHOOT`,
  `IDLE`/`STOW` for `IDLE`. Goals are set only on state transitions; tracking suppliers read the
  latest `AimSolution`, computed once per loop.
- Logs the solution (virtual target pose, distance, valid) and state to AdvantageKit.

### Phase 1 changes

- `Turret.isTargetReachable()` returns the last wrap result's `reachable` flag.
- `Superstructure` (2026) uses `TurretShooter` and `Indexer`: `SHOOT` → `turretShooter`
  request `SHOOT`; intake/outtake unchanged; the rollers no longer stand in for the feeder.
  Placeholder target suppliers are removed.
- `lib/AllianceFlip` ported from 2026 (field length/width from WPILib's 2026 AprilTag layout).
- `TurretShooterConstants` derives the hub center like 2026 `FieldConstants`: tag 26 x + half
  the hub width (47 in), field-width center y.

## Pivoting elevator (`subsystems/pivotelevator/`) — 2025 Reefscape

### Hardware ("canivore")

- Pivot: leader/follower Krakens (45, 46), CANcoder on the pivot axle (47), FusedCANcoder.
- Telescope: leader/follower Krakens (48, 49); Talon units are meters of extension;
  current-based homing to the retracted hardstop (Phase 1 elevator approach).
- Wrist: Kraken X44 (50), CANcoder on the wrist axle (51), FusedCANcoder.
- Fused CANcoders keep position and velocity signals at the fast rate (Phase 1 lesson).

### Geometry and kinematics

- `JointPose(Angle pivot, Distance extension, Angle wrist)`: pivot from horizontal; extension
  beyond fully retracted; wrist relative to the telescope axis.
- `RETRACTED_LENGTH`: pivot axis to wrist axis with the telescope fully retracted.
- Forward: wrist point = (RETRACTED_LENGTH + extension) · (cos pivot, sin pivot); end-effector
  absolute angle = pivot + wrist.
- Inverse from (wrist point x, z, end-effector absolute angle): pivot = atan2(z, x),
  extension = hypot(x, z) − RETRACTED_LENGTH, wrist = absolute − pivot. Empty if the extension is
  outside [0, MAX_EXTENSION].

### Goals

`STOW, CORAL_STATION, GROUND_INTAKE, L1, L2, L3, L4, LOWER_ALGAE, UPPER_ALGAE, PROCESSOR, BARGE`,
each a `JointPose` or a Cartesian point + end-effector angle; `TRACKING` follows a supplied
Cartesian target.

### Feedforward (`PivotElevatorDynamics`)

Masses and centers of mass from constants: base (fixed pivot section), carriage (moving stage),
wrist (wrist + end effector).

- Telescope force = (m_carriage + m_wrist) · g · sin(pivot).
- Pivot torque = g · [(m_base·r_base + m_carriage·(r_carriage + ext) + m_wrist·(L0 + ext))·cos(pivot)
  + m_wrist·r_wrist·cos(pivot + wrist)].
- Wrist torque = m_wrist · g · r_wrist · cos(pivot + wrist).

Each is converted to volts through the Kraken `DCMotor` model and the joint's gearing (telescope:
force × drum radius), and passed as Motion Magic `FeedForward`. Slot kG is 0 for all three joints.

### Safety

- **Extension envelope:** `maxExtension(pivot)` = min of `MAX_EXTENSION`; the height limit
  (wrist point z ≤ `MAX_HEIGHT` above the pivot axis); and the reach limit (wrist point x ≤
  `MAX_REACH` in front of the pivot axis, same behind). During any move the commanded extension is
  clamped to the envelope at both the current and the target pivot angle.
- **Retract before big swings:** if |pivot target − pivot now| > `SWING_THRESHOLD` (default 25°)
  and extension > `SAFE_EXTENSION`, the move runs as sub-states:
  `RETRACTING` (telescope → `SAFE_EXTENSION`, wrist → `WRIST_TUCK`, pivot holds) →
  `SWINGING` (pivot → target; telescope and wrist hold) → `EXTENDING` (telescope and wrist → goal).
  Otherwise all joints move together (`MOVING`).

### States

`DISABLED, FAULT, HOMING, MOVING, RETRACTING, SWINGING, EXTENDING, AT_GOAL, JAMMED, SYSID`.
`AT_GOAL` requires all three joints in tolerance. Jam detection and move timeouts per joint as in
Phase 1. A telescope motor reboot clears homing.

### SysId

Pivot, telescope, and wrist routines; the joints not under test hold position with feedforward.

### Simulation (`PivotElevatorDynamics.simulate`)

Coupled model: pivot inertia I(ext) = I_base + m_carriage·(r_carriage + ext)² + m_wrist·(L0 + ext)²
plus motor rotor inertia reflected through each joint's gearing (estimated Kraken values; without
it the telescope responds in ~3 ms and the simulated Talon's current limit limit-cycles);
gravity as above; telescope m·a = F_motor − (m_carriage + m_wrist)·g·sin(pivot); wrist inertia
about its axis. Coriolis/centrifugal cross terms are omitted (documented approximation). RK4 with
substeps and limit clamping, like `DoubleArmDynamics`.

## Wiring and OpModes

- `Robot` adds `drive`, `indexer`, `turretShooter`, `pivotElevator`; the superstructure takes the
  turret shooter, indexer, extension intake, and rollers.
- Teleop: driver (port 0) field-centric drive on the sticks, X-lock on left stick press, plus the
  existing superstructure bindings; operator (port 1) unchanged; port 2 pivoting elevator goals
  (A/B/X/Y = L1–L4, D-pad = barge / stow / algae low / algae high, bumpers = coral station /
  ground intake, back = processor).
- New SysId Utility OpModes: drive translation, steer, rotation; indexer spindexer, kicker; pivot
  elevator pivot, telescope, wrist.

## Verification

- `./gradlew build` passes.
- Enabled headless sim with a temporary (uncommitted) patch:
  1. The drive follows a scripted circle around the 2026 hub at ~2 m/s with the superstructure
     in `SHOOT`; the turret shooter reaches `READY` and `FEEDING`, and moving out past the shot
     map's range shows `NO_SHOT`.
  2. The pivoting elevator goes `STOW → L4 → GROUND_INTAKE`; the large swing shows
     `RETRACTING → SWINGING → EXTENDING`, and logged extension never exceeds the envelope.
- jshell spot checks (not committed): `AimSolver` lead direction and convergence for a moving
  robot; pivot elevator forward/inverse kinematics round trip and envelope values.

## Risks

- **CTRE swerve on 2027 alpha:** `SwerveDrivetrain` constructors and the generated
  `TunerConstants` builder API may differ from 2026; port against the 26.70 jar.
- **2026 AprilTag layout in WPILib 2027 alpha:** the enum name for the 2026 field may differ;
  verify at implementation (fallback: hard-code the hub center from the 2026 field drawing).
- **Coupled sim fidelity:** the pivot elevator sim omits cross terms; it validates sequencing
  and state logic, not tuning.
- **Placeholder values:** every new gain, mass, ID (other than the 2026 swerve), shot map point,
  and time of flight must be measured on the robot.
