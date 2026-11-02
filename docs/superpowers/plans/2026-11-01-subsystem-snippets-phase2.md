# Subsystem Snippets Phase 2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Post-implementation changes (2026-11-01), found in the enabled sim check:** (1) Phoenix sim puts every CAN bus on one simulated bus, so the swerve's 2026 IDs on "Comp" collided with snippet Talons; arm 15→17, double-arm elbow 22→19, intake pivot 25→28, and `Constants.CAN` documents the rule. (2) The turret feedforward is now the target's robot-relative angular velocity (`AimSolution.turretVelocity()` = bearing rate − yaw rate) instead of −yaw rate, which drove oscillation while circling. (3) `TurretShooter` gates shots on its own `AIM_TOLERANCE` (2°, wrapped turret error) instead of `turret.atGoal()` (0.5°, for static goals). (4) `PivotElevatorDynamics` includes Kraken rotor inertia reflected through the gearing (estimated constants), which keeps the simulated Talon's current limiting from limit-cycling on the light telescope. The repo code is the source of truth; code blocks below show the original plan.

**Goal:** Add a CTRE swerve drive, a 2026 indexer, a shoot-on-the-move turret shooter coordinator, and a 2025 pivot + telescope + wrist pivoting elevator to the Phase 1 snippet robot.

**Architecture:** Same patterns as Phase 1 (AdvantageKit IO layers, Commands v3 `Mechanism`s with their own state machines, WPILib units, Krakens with VoltageFOC, per-snippet constants, v3 `SysIdRoutine`). `Drive` extends CTRE's `SwerveDrivetrain` and implements `Mechanism`. `TurretShooter` is a coordinator over the Phase 1 turret/flywheel/hood plus the new indexer, fed by a pure `AimSolver`. `PivotElevator` is one mechanism owning three joint IOs, like the Phase 1 double arm.

**Tech Stack:** Java 25, WPILib 2027.0.0-alpha-8, Commands v3, AdvantageKit 27.0.0-alpha-7, Phoenix 6 26.70.0-alpha-2 (incl. `com.ctre.phoenix6.swerve`).

**Spec:** `docs/superpowers/specs/2026-11-01-subsystem-snippets-phase2-design.md` (Phase 1 spec and plan for conventions).

## Global Constraints

- Branch `phase2-compound-mechanisms`; commit after each task with the message set to the subsystem name only (plus the Co-Authored-By trailer).
- Build command (portable JDK in the session scratchpad):
  `cd /home/levi/repos/robotics/Subsystem-Snippets && JAVA_HOME=/tmp/claude-1000/-home-levi-repos-robotics-Subsystem-Snippets/ff5d6909-53c9-4487-b7d4-72f2b59745cc/scratchpad/jdk ./gradlew build --console=plain`
- Sim command: same `JAVA_HOME`, `./gradlew run` (the 2027 GradleRIO removed `simulateJava`).
- 2027 API facts verified against the jars: `ChassisVelocities` (fields `vx`, `vy`, `omega`; `toFieldRelative(Rotation2d)`), `SwerveModuleVelocity`, `SwerveDriveState.Velocity` (not `Speeds`), `SwerveDrivetrainConstants.withNetwork(CANBus)`, `CANBus(String)` (no hoot path), `setOperatorForwardDirection(Rotation2d)`, `MatchState.getAlliance()`, `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`, `Translation2d.getAngle()` returns `Optional` (use `Math.atan2`), `Rotation2d.ZERO`/`Rotation2d.PI`, `Math.clamp` (no `MathUtil.clamp`), D-pad triggers are `dpadUp()` etc., CAN IDs 0–62.
- Fused CANcoders must keep `getPosition()`/`getVelocity()` at the fast rate before `optimizeBusUtilizationForAll` (Phase 1 fix).
- IOs call `setControl` directly each loop (no ControlSender), passing units into requests where Phoenix accepts them.
- CAN IDs: drive keeps its 2026 IDs on CANivore "Comp"; pivot elevator 45–51 and indexer 52–54 on "canivore".
- No new unit tests; verification is build + enabled headless sim with a temporary uncommitted patch + jshell spot checks not committed.
- Deviations from the spec, decided while planning: (1) Drive logs from `getStateCopy()` on the main loop instead of a `registerTelemetry` callback (same thread-safety, less code); (2) any pivot swing larger than `SWING_THRESHOLD` runs the `RETRACTING → SWINGING → EXTENDING` sequence (`RETRACTING` finishes immediately when already retracted) so the telescope never extends mid-swing; (3) `Superstructure` states become `IDLING, INTAKING, SHOOTING, OUTTAKING` (spin-up/feed moved into `TurretShooter`), and outtake uses only the intake rollers.

## Extraction convention

Each code block is preceded by a `File:` line; a helper (`extract.py` in the scratchpad, from Phase 1) writes every block of one task: `python3 -I <scratchpad>/extract.py docs/superpowers/plans/2026-11-01-subsystem-snippets-phase2.md . <task>`.

---

### Task 1: Lib — field constant, alliance flip, SysId state hook

**Files:**
- Modify (full replacement): `src/main/java/frc/robot/Constants.java`, `src/main/java/frc/robot/lib/SysIdRoutine.java`
- Create: `src/main/java/frc/robot/lib/AllianceFlip.java`

**Interfaces:**
- Produces: `Constants.FIELD` (`org.wpilib.fields.Field`); `AllianceFlip.shouldFlip()`, `apply(Translation2d)`, `apply(Rotation2d)`, `apply(Pose2d)`; new `SysIdRoutine` constructor with a trailing `Consumer<String> stateLogger` (existing 6-argument constructor unchanged).

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/Constants.java`
```java
package frc.robot;

import static org.wpilib.units.Units.Milliseconds;

import com.ctre.phoenix6.CANBus;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Time;

/**
 * Robot-wide constants: execution mode, loop period, CAN buses, and the field.
 *
 * <p>Mechanism constants live next to each mechanism (for example {@code ElevatorConstants}) so a
 * snippet can be copied into another robot with its constants.
 */
public final class Constants {
  private Constants() {}

  /** Execution mode of the robot project. */
  public enum Mode {
    /** Running on a physical robot. */
    REAL,

    /** Running a physics simulation. */
    SIM,

    /** Replaying from an AdvantageKit log file. */
    REPLAY
  }

  /** Mode used when not on a real robot. Change to {@link Mode#REPLAY} to replay a log. */
  public static final Mode SIM_MODE = Mode.SIM;

  /** Current robot execution mode. */
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  /** Main loop period. Physics sims step by this amount each loop. */
  public static final Time LOOP_PERIOD = Milliseconds.of(20);

  /** The field this robot plays on (AprilTag poses, length, width). */
  public static final Field FIELD = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  /** CAN buses. */
  public static final class CAN {
    private CAN() {}

    /** Systemcore built-in CAN port 0. */
    public static final CANBus SYSTEMCORE = new CANBus(CANPort.CAN_S0);

    /** CANivore, by name. */
    public static final CANBus CANIVORE = new CANBus("canivore");
  }

  /** Global telemetry tuning flag (disable during competition for optimal loop timing). */
  public static final boolean TUNING_MODE = true;
}
```

File: `src/main/java/frc/robot/lib/AllianceFlip.java`
```java
package frc.robot.lib;

import frc.robot.Constants;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Converts blue-alliance field positions to the robot's alliance. Assumes a rotationally
 * symmetric field (2026 REBUILT), so red positions are blue positions rotated 180 degrees about
 * the field center. Defaults to blue when the Driver Station has not reported an alliance.
 */
public final class AllianceFlip {
  private AllianceFlip() {}

  public static boolean shouldFlip() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  public static Translation2d apply(Translation2d translation) {
    if (!shouldFlip()) {
      return translation;
    }
    return new Translation2d(
        Constants.FIELD.getFieldLength() - translation.getX(),
        Constants.FIELD.getFieldWidth() - translation.getY());
  }

  public static Rotation2d apply(Rotation2d rotation) {
    return shouldFlip() ? rotation.plus(Rotation2d.PI) : rotation;
  }

  public static Pose2d apply(Pose2d pose) {
    return shouldFlip()
        ? new Pose2d(apply(pose.getTranslation()), apply(pose.getRotation()))
        : pose;
  }
}
```

File: `src/main/java/frc/robot/lib/SysIdRoutine.java`
```java
package frc.robot.lib;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;
import java.util.function.DoubleFunction;
import java.util.function.Predicate;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.Timer;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;

/**
 * Commands v3 version of WPILib's SysIdRoutine (v3 does not ship one).
 *
 * <p>Each test is a command requiring the mechanism. The test state is logged to {@code
 * <name>/SysIdState} through AdvantageKit, and position/velocity/voltage come from the mechanism's
 * logged IO inputs, so the AdvantageKit log loads directly into the SysId tool. An optional state
 * logger also receives the state (the drive uses it to write CTRE's SignalLogger).
 */
public final class SysIdRoutine {
  /** Test direction. Forward is positive voltage. */
  public enum Direction {
    FORWARD,
    REVERSE
  }

  /**
   * @param rampRate quasistatic voltage ramp rate
   * @param stepVoltage dynamic test step voltage
   * @param timeout longest a single test may run
   */
  public record Config(Velocity<VoltageUnit> rampRate, Voltage stepVoltage, Time timeout) {}

  private static final Time PAUSE_BETWEEN_TESTS = Seconds.of(1.0);

  private final String name;
  private final Mechanism mechanism;
  private final Consumer<Voltage> drive;
  private final Runnable stop;
  private final Predicate<Direction> atLimit;
  private final Config config;
  private final Consumer<String> stateLogger;

  /**
   * @param name log prefix, normally the mechanism name
   * @param mechanism mechanism the tests require
   * @param drive applies a test voltage; the mechanism treats the first call as the test starting
   * @param stop called once when a test ends for any reason
   * @param atLimit true when the mechanism must not travel further in a direction; a test in that
   *     direction ends (or never starts)
   */
  public SysIdRoutine(
      String name,
      Mechanism mechanism,
      Consumer<Voltage> drive,
      Runnable stop,
      Predicate<Direction> atLimit,
      Config config) {
    this(name, mechanism, drive, stop, atLimit, config, state -> {});
  }

  /**
   * Same as the six-argument constructor, plus a logger that receives every test state string
   * (for example {@code "quasistatic-forward"}).
   */
  public SysIdRoutine(
      String name,
      Mechanism mechanism,
      Consumer<Voltage> drive,
      Runnable stop,
      Predicate<Direction> atLimit,
      Config config,
      Consumer<String> stateLogger) {
    this.name = name;
    this.mechanism = mechanism;
    this.drive = drive;
    this.stop = stop;
    this.atLimit = atLimit;
    this.config = config;
    this.stateLogger = stateLogger;
  }

  /** Voltage ramps up at the configured rate. */
  public Command quasistatic(Direction direction) {
    double sign = direction == Direction.FORWARD ? 1.0 : -1.0;
    double voltsPerSecond = config.rampRate().baseUnitMagnitude();
    return test(
        direction == Direction.FORWARD
            ? SysIdRoutineLog.State.QUASISTATIC_FORWARD
            : SysIdRoutineLog.State.QUASISTATIC_REVERSE,
        direction,
        seconds -> Volts.of(sign * voltsPerSecond * seconds));
  }

  /** Voltage steps straight to the configured step voltage. */
  public Command dynamic(Direction direction) {
    double sign = direction == Direction.FORWARD ? 1.0 : -1.0;
    Voltage step = Volts.of(sign * config.stepVoltage().in(Volts));
    return test(
        direction == Direction.FORWARD
            ? SysIdRoutineLog.State.DYNAMIC_FORWARD
            : SysIdRoutineLog.State.DYNAMIC_REVERSE,
        direction,
        seconds -> step);
  }

  /**
   * All four tests back to back. Directions alternate so positional mechanisms reposition
   * themselves between tests; between tests the mechanism holds where the last test stopped.
   */
  public Command all() {
    return Command.sequence(
            quasistatic(Direction.FORWARD),
            pause(),
            quasistatic(Direction.REVERSE),
            pause(),
            dynamic(Direction.FORWARD),
            pause(),
            dynamic(Direction.REVERSE))
        .named(name + " SysId All");
  }

  private Command pause() {
    return Command.waitFor(PAUSE_BETWEEN_TESTS).named(name + " SysId Pause");
  }

  private Command test(
      SysIdRoutineLog.State state, Direction direction, DoubleFunction<Voltage> voltageAtTime) {
    return mechanism
        .run(
            coroutine -> {
              Timer timer = new Timer();
              timer.start();
              while (!timer.hasElapsed(config.timeout()) && !atLimit.test(direction)) {
                drive.accept(voltageAtTime.apply(timer.get()));
                Logger.recordOutput(name + "/SysIdState", state.toString());
                stateLogger.accept(state.toString());
                coroutine.yield();
              }
            })
        .whenExited(
            () -> {
              stop.run();
              Logger.recordOutput(name + "/SysIdState", SysIdRoutineLog.State.NONE.toString());
              stateLogger.accept(SysIdRoutineLog.State.NONE.toString());
            })
        .named(name + " SysId " + state);
  }
}
```

- [ ] **Step 2: Build** — expected `BUILD SUCCESSFUL`.
- [ ] **Step 3: Commit** — message `Lib`.

---

### Task 2: Drive (CTRE swerve, 2026 constants)

**Files:**
- Create: `src/main/java/frc/robot/subsystems/drive/TunerConstants.java`, `DriveConstants.java`, `Drive.java`

**Interfaces:**
- Consumes: Task 1 `SysIdRoutine` 7-argument constructor.
- Produces: `TunerConstants.createDrivetrain()` → `Drive`; `Drive` methods `Command drive(Supplier<SwerveRequest>)`, `Command fieldCentric(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise)` (inputs are −1..1 fractions), `Command brake()`, `Pose2d getPose()`, `ChassisVelocities getFieldVelocity()`, `AngularVelocity getYawRate()`, `SysIdRoutine getTranslationSysIdRoutine()`, `getSteerSysIdRoutine()`, `getRotationSysIdRoutine()`; inherited `resetPose(Pose2d)`, `addVisionMeasurement(...)`, `setControl(SwerveRequest)`.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/drive/TunerConstants.java`
```java
package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import org.wpilib.units.measure.*;

/**
 * 2064's 2026 swerve constants (generated by the 2026 Tuner X Swerve Project Generator), ported to
 * the 2027 Phoenix API. Regenerate with Tuner X for a new drivetrain and keep {@link
 * #createDrivetrain()} returning {@link Drive}.
 */
public final class TunerConstants {
  private TunerConstants() {}

  // Both sets of gains need to be tuned to your individual robot.
  private static final Slot0Configs steerGains =
      new Slot0Configs()
          .withKP(100)
          .withKI(0)
          .withKD(0.5)
          .withKS(0.1)
          .withKV(2.49)
          .withKA(0)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  private static final Slot0Configs driveGains =
      new Slot0Configs().withKP(0.1).withKI(0).withKD(0).withKS(0).withKV(0.124);

  private static final ClosedLoopOutputType kSteerClosedLoopOutput = ClosedLoopOutputType.Voltage;
  private static final ClosedLoopOutputType kDriveClosedLoopOutput = ClosedLoopOutputType.Voltage;

  private static final DriveMotorArrangement kDriveMotorType =
      DriveMotorArrangement.TalonFX_Integrated;
  private static final SteerMotorArrangement kSteerMotorType =
      SteerMotorArrangement.TalonFX_Integrated;

  // When not Pro-licensed, Fused*/Sync* automatically fall back to Remote*
  private static final SteerFeedbackType kSteerFeedbackType = SteerFeedbackType.FusedCANcoder;

  // The stator current at which the wheels start to slip
  private static final Current kSlipCurrent = Amps.of(100);

  private static final TalonFXConfiguration driveInitialConfigs = new TalonFXConfiguration();
  private static final TalonFXConfiguration steerInitialConfigs =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  // Azimuth needs little torque; a low stator limit helps avoid brownouts.
                  .withStatorCurrentLimit(Amps.of(20))
                  .withStatorCurrentLimitEnable(true));
  private static final CANcoderConfiguration encoderInitialConfigs = new CANcoderConfiguration();
  // Configs for the Pigeon 2; leave this null to skip applying Pigeon 2 configs
  private static final Pigeon2Configuration pigeonConfigs = null;

  /** All swerve devices share this CANivore (separate from the "canivore" snippet bus). */
  public static final CANBus kCANBus = new CANBus("Comp");

  /** Theoretical free speed at 12 V; tune on the robot. */
  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(5.12);

  // Every 1 rotation of the azimuth results in kCoupleRatio drive motor turns
  private static final double kCoupleRatio = 3.857142857142857;

  private static final double kDriveGearRatio = 6.026785714285714;
  private static final double kSteerGearRatio = 26.09090909090909;
  private static final Distance kWheelRadius = Inches.of(2);

  private static final boolean kInvertLeftSide = false;
  private static final boolean kInvertRightSide = true;

  private static final int kPigeonId = 60;

  // These are only used for simulation
  private static final MomentOfInertia kSteerInertia = KilogramSquareMeters.of(0.01);
  private static final MomentOfInertia kDriveInertia = KilogramSquareMeters.of(0.01);
  private static final Voltage kSteerFrictionVoltage = Volts.of(0.2);
  private static final Voltage kDriveFrictionVoltage = Volts.of(0.2);

  public static final SwerveDrivetrainConstants DrivetrainConstants =
      new SwerveDrivetrainConstants()
          .withNetwork(kCANBus)
          .withPigeon2Id(kPigeonId)
          .withPigeon2Configs(pigeonConfigs);

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      ConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorGearRatio(kDriveGearRatio)
              .withSteerMotorGearRatio(kSteerGearRatio)
              .withCouplingGearRatio(kCoupleRatio)
              .withWheelRadius(kWheelRadius)
              .withSteerMotorGains(steerGains)
              .withDriveMotorGains(driveGains)
              .withSteerMotorClosedLoopOutput(kSteerClosedLoopOutput)
              .withDriveMotorClosedLoopOutput(kDriveClosedLoopOutput)
              .withSlipCurrent(kSlipCurrent)
              .withSpeedAt12Volts(kSpeedAt12Volts)
              .withDriveMotorType(kDriveMotorType)
              .withSteerMotorType(kSteerMotorType)
              .withFeedbackSource(kSteerFeedbackType)
              .withDriveMotorInitialConfigs(driveInitialConfigs)
              .withSteerMotorInitialConfigs(steerInitialConfigs)
              .withEncoderInitialConfigs(encoderInitialConfigs)
              .withSteerInertia(kSteerInertia)
              .withDriveInertia(kDriveInertia)
              .withSteerFrictionVoltage(kSteerFrictionVoltage)
              .withDriveFrictionVoltage(kDriveFrictionVoltage);

  // Front Left
  private static final int kFrontLeftDriveMotorId = 15;
  private static final int kFrontLeftSteerMotorId = 25;
  private static final int kFrontLeftEncoderId = 5;
  private static final Angle kFrontLeftEncoderOffset = Rotations.of(-0.140625);
  private static final boolean kFrontLeftSteerMotorInverted = false;
  private static final boolean kFrontLeftEncoderInverted = false;
  private static final Distance kFrontLeftXPos = Inches.of(10.875);
  private static final Distance kFrontLeftYPos = Inches.of(10.875);

  // Front Right
  private static final int kFrontRightDriveMotorId = 12;
  private static final int kFrontRightSteerMotorId = 22;
  private static final int kFrontRightEncoderId = 2;
  private static final Angle kFrontRightEncoderOffset = Rotations.of(-0.442138671875);
  private static final boolean kFrontRightSteerMotorInverted = false;
  private static final boolean kFrontRightEncoderInverted = false;
  private static final Distance kFrontRightXPos = Inches.of(10.875);
  private static final Distance kFrontRightYPos = Inches.of(-10.875);

  // Back Left
  private static final int kBackLeftDriveMotorId = 13;
  private static final int kBackLeftSteerMotorId = 23;
  private static final int kBackLeftEncoderId = 3;
  private static final Angle kBackLeftEncoderOffset = Rotations.of(-0.033935546875);
  private static final boolean kBackLeftSteerMotorInverted = false;
  private static final boolean kBackLeftEncoderInverted = false;
  private static final Distance kBackLeftXPos = Inches.of(-10.875);
  private static final Distance kBackLeftYPos = Inches.of(10.875);

  // Back Right
  private static final int kBackRightDriveMotorId = 14;
  private static final int kBackRightSteerMotorId = 24;
  private static final int kBackRightEncoderId = 4;
  private static final Angle kBackRightEncoderOffset = Rotations.of(0.064453125);
  private static final boolean kBackRightSteerMotorInverted = false;
  private static final boolean kBackRightEncoderInverted = false;
  private static final Distance kBackRightXPos = Inches.of(-10.875);
  private static final Distance kBackRightYPos = Inches.of(-10.875);

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontLeft =
          ConstantCreator.createModuleConstants(
              kFrontLeftSteerMotorId,
              kFrontLeftDriveMotorId,
              kFrontLeftEncoderId,
              kFrontLeftEncoderOffset,
              kFrontLeftXPos,
              kFrontLeftYPos,
              kInvertLeftSide,
              kFrontLeftSteerMotorInverted,
              kFrontLeftEncoderInverted);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontRight =
          ConstantCreator.createModuleConstants(
              kFrontRightSteerMotorId,
              kFrontRightDriveMotorId,
              kFrontRightEncoderId,
              kFrontRightEncoderOffset,
              kFrontRightXPos,
              kFrontRightYPos,
              kInvertRightSide,
              kFrontRightSteerMotorInverted,
              kFrontRightEncoderInverted);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackLeft =
          ConstantCreator.createModuleConstants(
              kBackLeftSteerMotorId,
              kBackLeftDriveMotorId,
              kBackLeftEncoderId,
              kBackLeftEncoderOffset,
              kBackLeftXPos,
              kBackLeftYPos,
              kInvertLeftSide,
              kBackLeftSteerMotorInverted,
              kBackLeftEncoderInverted);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackRight =
          ConstantCreator.createModuleConstants(
              kBackRightSteerMotorId,
              kBackRightDriveMotorId,
              kBackRightEncoderId,
              kBackRightEncoderOffset,
              kBackRightXPos,
              kBackRightYPos,
              kInvertRightSide,
              kBackRightSteerMotorInverted,
              kBackRightEncoderInverted);

  /** Creates the drivetrain. Call once. */
  public static Drive createDrivetrain() {
    return new Drive(DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight);
  }
}
```

File: `src/main/java/frc/robot/subsystems/drive/DriveConstants.java`
```java
package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.*;

/** Drive constants beyond the Tuner X generated {@link TunerConstants}. */
public final class DriveConstants {
  private DriveConstants() {}

  public static final LinearVelocity MAX_SPEED = TunerConstants.kSpeedAt12Volts;
  public static final AngularVelocity MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75);
  /** Joystick deadband as a fraction of full speed (2026: 10%). */
  public static final double DEADBAND = 0.1;

  /** Forward direction for each alliance's driver. */
  public static final Rotation2d BLUE_PERSPECTIVE = Rotation2d.ZERO;

  public static final Rotation2d RED_PERSPECTIVE = Rotation2d.PI;

  /** CTRE swerve sim step (runs faster than the robot loop so PID behaves). */
  public static final Time SIM_LOOP_PERIOD = Milliseconds.of(4);

  public static final SysIdRoutine.Config TRANSLATION_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(10.0));
  public static final SysIdRoutine.Config STEER_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(7.0), Seconds.of(10.0));
  /** Rotation SysId passes rad/s through the volts channel (CTRE convention). */
  public static final SysIdRoutine.Config ROTATION_SYSID =
      new SysIdRoutine.Config(
          Volts.of(Math.PI / 6.0).per(Second), Volts.of(Math.PI), Seconds.of(10.0));
}
```

File: `src/main/java/frc/robot/subsystems/drive/Drive.java`
```java
package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.lib.SysIdRoutine;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.AngularVelocity;

/**
 * CTRE swerve drivetrain as a Commands v3 mechanism (2064's 2026 drivetrain).
 *
 * <p>CTRE runs odometry on its own thread. The main-loop periodic callback logs a copy of the
 * latest state to AdvantageKit as outputs (visible in AdvantageScope, not re-computed in replay).
 * The default command applies an idle request so the robot never keeps a stale request.
 */
public class Drive extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Mechanism {
  private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();
  private final SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.FieldCentric fieldCentricRequest =
      new SwerveRequest.FieldCentric()
          .withDeadband(MAX_SPEED.in(MetersPerSecond) * DEADBAND)
          .withRotationalDeadband(MAX_ANGULAR_RATE.in(RadiansPerSecond) * DEADBAND)
          .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SysIdSwerveTranslation translationRequest =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SwerveRequest.SysIdSwerveSteerGains steerRequest =
      new SwerveRequest.SysIdSwerveSteerGains();
  private final SwerveRequest.SysIdSwerveRotation rotationRequest =
      new SwerveRequest.SysIdSwerveRotation();

  private final SysIdRoutine translationSysId;
  private final SysIdRoutine steerSysId;
  private final SysIdRoutine rotationSysId;

  private boolean appliedOperatorPerspective = false;
  private Notifier simNotifier = null;
  private double lastSimTime = 0.0;

  public Drive(
      SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
    super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);

    translationSysId =
        new SysIdRoutine(
            "Drive/Translation",
            this,
            volts -> setControl(translationRequest.withVolts(volts)),
            () -> setControl(idleRequest),
            direction -> false,
            TRANSLATION_SYSID,
            state -> SignalLogger.writeString("SysIdTranslation_State", state));
    steerSysId =
        new SysIdRoutine(
            "Drive/Steer",
            this,
            volts -> setControl(steerRequest.withVolts(volts)),
            () -> setControl(idleRequest),
            direction -> false,
            STEER_SYSID,
            state -> SignalLogger.writeString("SysIdSteer_State", state));
    rotationSysId =
        new SysIdRoutine(
            "Drive/Rotation",
            this,
            volts -> {
              // The "volts" are really rad/s (CTRE convention for rotation SysId).
              setControl(rotationRequest.withRotationalRate(volts.in(Volts)));
              SignalLogger.writeDouble("Rotational_Rate", volts.in(Volts));
            },
            () -> setControl(idleRequest),
            direction -> false,
            ROTATION_SYSID,
            state -> SignalLogger.writeString("SysIdRotation_State", state));

    if (Utils.isSimulation()) {
      startSimThread();
    }
    setDefaultCommand(drive(() -> idleRequest));
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  /** Applies a request every loop while the command runs. */
  public Command drive(Supplier<SwerveRequest> request) {
    return runRepeatedly(() -> setControl(request.get())).named("Drive");
  }

  /**
   * Field-centric driving from joystick fractions (-1..1), operator perspective applied.
   *
   * @param forward away from the driver
   * @param left to the driver's left
   * @param counterClockwise rotation
   */
  public Command fieldCentric(
      DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
    return runRepeatedly(
            () ->
                setControl(
                    fieldCentricRequest
                        .withVelocityX(forward.getAsDouble() * MAX_SPEED.in(MetersPerSecond))
                        .withVelocityY(left.getAsDouble() * MAX_SPEED.in(MetersPerSecond))
                        .withRotationalRate(
                            counterClockwise.getAsDouble() * MAX_ANGULAR_RATE.in(RadiansPerSecond))))
        .named("Drive Field Centric");
  }

  /** X-locks the wheels while the command runs. */
  public Command brake() {
    return runRepeatedly(() -> setControl(brakeRequest)).named("Drive Brake");
  }

  public Pose2d getPose() {
    return getState().Pose;
  }

  /** Robot velocity in the field frame (vx, vy in m/s; omega in rad/s). */
  public ChassisVelocities getFieldVelocity() {
    var state = getState();
    return state.Velocity.toFieldRelative(state.Pose.getRotation());
  }

  public AngularVelocity getYawRate() {
    return RadiansPerSecond.of(getState().Velocity.omega);
  }

  public SysIdRoutine getTranslationSysIdRoutine() {
    return translationSysId;
  }

  public SysIdRoutine getSteerSysIdRoutine() {
    return steerSysId;
  }

  public SysIdRoutine getRotationSysIdRoutine() {
    return rotationSysId;
  }

  private void periodic() {
    // Apply the operator perspective once, then only while disabled (2026 behaviour), so driving
    // never changes mid-match but a mid-match code restart still gets the right perspective.
    if (!appliedOperatorPerspective || RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              alliance -> {
                setOperatorForwardDirection(
                    alliance == Alliance.RED ? RED_PERSPECTIVE : BLUE_PERSPECTIVE);
                appliedOperatorPerspective = true;
              });
    }

    var state = getStateCopy();
    Logger.recordOutput("Drive/Pose", state.Pose);
    Logger.recordOutput("Drive/Velocity", state.Velocity);
    Logger.recordOutput("Drive/ModuleVelocities", state.ModuleVelocities);
    Logger.recordOutput("Drive/ModuleTargets", state.ModuleTargets);
    Logger.recordOutput("Drive/OdometryFrequency", 1.0 / state.OdometryPeriod);
    Logger.recordOutput("Drive/FailedDaqs", state.FailedDaqs);
  }

  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double now = Utils.getCurrentTimeSeconds();
              double dt = now - lastSimTime;
              lastSimTime = now;
              updateSimState(dt, RobotController.getBatteryVoltage());
            });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }
}
```

- [ ] **Step 2: Build** — expected `BUILD SUCCESSFUL`. If `Mechanism`'s default methods clash with a `SwerveDrivetrain` method, rename on our side and note it in the commit.
- [ ] **Step 3: Commit** — message `Drive`.

---
### Task 3: Indexer (2026 REBUILT) — spindexer + kicker

**Files:**
- Create in `src/main/java/frc/robot/subsystems/indexer/`: `IndexerConstants.java`, `IndexerIO.java`, `IndexerIOTalonFX.java`, `IndexerIOSim.java`, `Indexer.java`

**Interfaces:**
- Produces: `new Indexer(IndexerIO)`; `Indexer.Goal {IDLE, FEED, EJECT}`; `Indexer.State {DISABLED, FAULT, IDLE, FEEDING, CLEARING, EJECTING, SYSID}`; `setGoal`, `getGoal`, `getState`, `isFeeding()`, `hold(Goal)`, `getSpindexerSysIdRoutine()`, `getKickerSysIdRoutine()`.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/indexer/IndexerConstants.java`
```java
package frc.robot.subsystems.indexer;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Indexer constants from 2064's 2026 REBUILT robot: a spindexer and a two-motor kicker (now
 * Krakens). Voltages are the 2026 duty cycles × 12 V. PLACEHOLDER VALUES: tune on the robot.
 */
public final class IndexerConstants {
  private IndexerConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final int SPINDEXER_ID = 52;
  public static final int KICKER_LEADER_ID = 53;
  public static final int KICKER_FOLLOWER_ID = 54;
  public static final boolean SPINDEXER_INVERTED = true;
  public static final boolean KICKER_INVERTED = true;
  public static final boolean KICKER_FOLLOWER_OPPOSED = false;

  public static final double SPINDEXER_GEAR_RATIO = 10.0;
  public static final double KICKER_GEAR_RATIO = 1.0;

  public static final Current STATOR_LIMIT = Amps.of(35.0);
  public static final Current SUPPLY_LIMIT = Amps.of(30.0);

  public static final Voltage SPINDEXER_FEED_VOLTAGE = Volts.of(3.0);
  public static final Voltage KICKER_FEED_VOLTAGE = Volts.of(4.2);
  public static final Voltage SPINDEXER_EJECT_VOLTAGE = Volts.of(-3.0);
  public static final Voltage KICKER_EJECT_VOLTAGE = Volts.of(-3.0);
  /** Kicker voltage while clearing it after a feed. */
  public static final Voltage KICKER_CLEAR_VOLTAGE = Volts.of(-3.0);
  /** How long to clear the kicker after feeding stops. */
  public static final Time CLEAR_TIME = Seconds.of(0.25);

  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  public static final SysIdRoutine.Config SYSID_CONFIG =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(6.0), Seconds.of(8.0));

  public static final DCMotor SPINDEXER_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final DCMotor KICKER_SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final MomentOfInertia SPINDEXER_SIM_MOI = KilogramSquareMeters.of(0.02);
  public static final MomentOfInertia KICKER_SIM_MOI = KilogramSquareMeters.of(0.001);
}
```

File: `src/main/java/frc/robot/subsystems/indexer/IndexerIO.java`
```java
package frc.robot.subsystems.indexer;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Indexer hardware abstraction. The default methods do nothing (replay IO). */
public interface IndexerIO {
  @AutoLog
  class IndexerIOInputs {
    public boolean spindexerConnected = false;
    public boolean kickerLeaderConnected = false;
    public boolean kickerFollowerConnected = false;

    public AngularVelocity spindexerVelocity = RadiansPerSecond.zero();
    public Voltage spindexerAppliedVoltage = Volts.zero();
    public Current spindexerStatorCurrent = Amps.zero();
    public Temperature spindexerTemperature = Celsius.zero();

    public AngularVelocity kickerVelocity = RadiansPerSecond.zero();
    public Voltage kickerAppliedVoltage = Volts.zero();
    public Current kickerStatorCurrent = Amps.zero();
    public Temperature kickerTemperature = Celsius.zero();
  }

  default void updateInputs(IndexerIOInputs inputs) {}

  default void setSpindexerVoltage(Voltage voltage) {}

  default void setKickerVoltage(Voltage voltage) {}

  /** Both neutral (coast). */
  default void stop() {}
}
```

File: `src/main/java/frc/robot/subsystems/indexer/IndexerIOTalonFX.java`
```java
package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Spindexer and kicker Krakens, VoltageOut with FOC. */
public class IndexerIOTalonFX implements IndexerIO {
  protected final TalonFX spindexer = new TalonFX(SPINDEXER_ID, BUS);
  protected final TalonFX kickerLeader = new TalonFX(KICKER_LEADER_ID, BUS);
  protected final TalonFX kickerFollower = new TalonFX(KICKER_FOLLOWER_ID, BUS);

  private final VoltageOut spindexerRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut kickerRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<AngularVelocity> spindexerVelocity = spindexer.getVelocity();
  private final StatusSignal<Voltage> spindexerVoltage = spindexer.getMotorVoltage();
  private final StatusSignal<Current> spindexerStator = spindexer.getStatorCurrent();
  private final StatusSignal<Temperature> spindexerTemp = spindexer.getDeviceTemp();
  private final StatusSignal<AngularVelocity> kickerVelocity = kickerLeader.getVelocity();
  private final StatusSignal<Voltage> kickerVoltage = kickerLeader.getMotorVoltage();
  private final StatusSignal<Current> kickerStator = kickerLeader.getStatorCurrent();
  private final StatusSignal<Temperature> kickerTemp = kickerLeader.getDeviceTemp();

  public IndexerIOTalonFX() {
    PhoenixUtil.applyConfig(spindexer, config(SPINDEXER_INVERTED, SPINDEXER_GEAR_RATIO));
    var kickerConfig = config(KICKER_INVERTED, KICKER_GEAR_RATIO);
    PhoenixUtil.applyConfig(kickerLeader, kickerConfig);
    PhoenixUtil.applyConfig(kickerFollower, kickerConfig);
    kickerFollower.setControl(
        new Follower(
            KICKER_LEADER_ID,
            KICKER_FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        spindexerVelocity,
        spindexerVoltage,
        spindexerStator,
        kickerVelocity,
        kickerVoltage,
        kickerStator,
        kickerLeader.getDutyCycle(),
        kickerLeader.getTorqueCurrent());
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, spindexerTemp, kickerTemp);
    ParentDevice.optimizeBusUtilizationForAll(spindexer, kickerLeader, kickerFollower);
  }

  private static TalonFXConfiguration config(boolean inverted, double gearRatio) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = gearRatio;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        spindexerVelocity,
        spindexerVoltage,
        spindexerStator,
        spindexerTemp,
        kickerVelocity,
        kickerVoltage,
        kickerStator,
        kickerTemp);
    inputs.spindexerConnected = spindexer.isConnected();
    inputs.kickerLeaderConnected = kickerLeader.isConnected();
    inputs.kickerFollowerConnected = kickerFollower.isConnected();
    inputs.spindexerVelocity = spindexerVelocity.getValue();
    inputs.spindexerAppliedVoltage = spindexerVoltage.getValue();
    inputs.spindexerStatorCurrent = spindexerStator.getValue();
    inputs.spindexerTemperature = spindexerTemp.getValue();
    inputs.kickerVelocity = kickerVelocity.getValue();
    inputs.kickerAppliedVoltage = kickerVoltage.getValue();
    inputs.kickerStatorCurrent = kickerStator.getValue();
    inputs.kickerTemperature = kickerTemp.getValue();
  }

  @Override
  public void setSpindexerVoltage(Voltage voltage) {
    spindexer.setControl(spindexerRequest.withOutput(voltage));
  }

  @Override
  public void setKickerVoltage(Voltage voltage) {
    kickerLeader.setControl(kickerRequest.withOutput(voltage));
  }

  @Override
  public void stop() {
    spindexer.setControl(neutralRequest);
    kickerLeader.setControl(neutralRequest);
  }
}
```

File: `src/main/java/frc/robot/subsystems/indexer/IndexerIOSim.java`
```java
package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/** Simulated indexer: real TalonFX IO plus a DCMotorSim per motor group. */
public class IndexerIOSim extends IndexerIOTalonFX {
  private final DCMotorSim spindexerPhysics =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              SPINDEXER_SIM_MOTOR, SPINDEXER_SIM_MOI.in(KilogramSquareMeters), SPINDEXER_GEAR_RATIO),
          SPINDEXER_SIM_MOTOR);
  private final DCMotorSim kickerPhysics =
      new DCMotorSim(
          Models.singleJointedArmFromPhysicalConstants(
              KICKER_SIM_MOTORS, KICKER_SIM_MOI.in(KilogramSquareMeters), KICKER_GEAR_RATIO),
          KICKER_SIM_MOTORS);
  private final TalonFXSimState spindexerSim = spindexer.getSimState();
  private final TalonFXSimState kickerSim = kickerLeader.getSimState();
  private final TalonFXSimState kickerFollowerSim = kickerFollower.getSimState();

  public IndexerIOSim() {
    spindexerSim.Orientation =
        SPINDEXER_INVERTED
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    kickerSim.Orientation =
        KICKER_INVERTED ? ChassisReference.Clockwise_Positive : ChassisReference.CounterClockwise_Positive;
    spindexerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    kickerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    kickerFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    double dt = Constants.LOOP_PERIOD.in(Seconds);
    spindexerSim.setSupplyVoltage(battery);
    kickerSim.setSupplyVoltage(battery);
    kickerFollowerSim.setSupplyVoltage(battery);

    spindexerPhysics.setInputVoltage(spindexerSim.getMotorVoltage());
    spindexerPhysics.update(dt);
    kickerPhysics.setInputVoltage(kickerSim.getMotorVoltage());
    kickerPhysics.update(dt);

    spindexerSim.setRawRotorPosition(
        Radians.of(spindexerPhysics.getAngularPosition()).in(Rotations) * SPINDEXER_GEAR_RATIO);
    spindexerSim.setRotorVelocity(
        RadiansPerSecond.of(spindexerPhysics.getAngularVelocity()).in(RotationsPerSecond)
            * SPINDEXER_GEAR_RATIO);
    kickerSim.setRawRotorPosition(
        Radians.of(kickerPhysics.getAngularPosition()).in(Rotations) * KICKER_GEAR_RATIO);
    kickerSim.setRotorVelocity(
        RadiansPerSecond.of(kickerPhysics.getAngularVelocity()).in(RotationsPerSecond)
            * KICKER_GEAR_RATIO);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/indexer/Indexer.java`
```java
package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * 2026 REBUILT-style indexer (spindexer + kicker) driven by its own state machine.
 *
 * <ul>
 *   <li>{@code IDLE}: both neutral.
 *   <li>{@code FEEDING}: spindexer and kicker push game pieces into the shooter.
 *   <li>{@code CLEARING}: after feeding stops, the kicker reverses briefly so nothing is left
 *       half-fed (the 2026 CLEARING_KICKER behaviour), then the indexer goes idle.
 *   <li>{@code EJECTING}: both reverse.
 *   <li>{@code FAULT} / {@code DISABLED} / {@code SYSID}: as for the other mechanisms.
 * </ul>
 */
public class Indexer implements Mechanism {
  public enum Goal {
    IDLE,
    FEED,
    EJECT
  }

  public enum State {
    DISABLED,
    FAULT,
    IDLE,
    FEEDING,
    CLEARING,
    EJECTING,
    SYSID
  }

  private enum Motor {
    SPINDEXER,
    KICKER
  }

  private final IndexerIO io;
  private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
  private final SysIdRoutine spindexerSysId;
  private final SysIdRoutine kickerSysId;
  private final Timer stateTimer = new Timer();
  private final Alert disconnectedAlert =
      new Alert("indexer-disconnected", "Indexer motor disconnected.", Alert.Level.HIGH);

  private State state = State.DISABLED;
  private Goal goal = Goal.IDLE;
  private Motor sysIdMotor = null;

  public Indexer(IndexerIO io) {
    this.io = io;
    spindexerSysId =
        new SysIdRoutine(
            "Indexer/Spindexer",
            this,
            voltage -> runSysIdVoltage(Motor.SPINDEXER, voltage),
            () -> sysIdMotor = null,
            direction -> false,
            SYSID_CONFIG);
    kickerSysId =
        new SysIdRoutine(
            "Indexer/Kicker",
            this,
            voltage -> runSysIdVoltage(Motor.KICKER, voltage),
            () -> sysIdMotor = null,
            direction -> false,
            SYSID_CONFIG);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setGoal(Goal newGoal) {
    goal = newGoal;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean isFeeding() {
    return state == State.FEEDING;
  }

  public SysIdRoutine getSpindexerSysIdRoutine() {
    return spindexerSysId;
  }

  public SysIdRoutine getKickerSysIdRoutine() {
    return kickerSysId;
  }

  /** Holds a goal while the command runs, then idles (clearing the kicker after a feed). */
  public Command hold(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(Goal.IDLE))
        .named("Indexer Hold " + target);
  }

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Indexer", inputs);

    State next = nextState();
    if (next != state) {
      state = next;
      stateTimer.restart();
    }
    applyOutput();

    disconnectedAlert.set(state == State.FAULT);
    Logger.recordOutput("Indexer/State", state);
    Logger.recordOutput("Indexer/Goal", goal);
  }

  private State nextState() {
    if (!inputs.spindexerConnected
        || !inputs.kickerLeaderConnected
        || !inputs.kickerFollowerConnected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdMotor != null) {
      return State.SYSID;
    }
    return switch (goal) {
      case FEED -> State.FEEDING;
      case EJECT -> State.EJECTING;
      case IDLE -> {
        boolean justFed = state == State.FEEDING;
        boolean stillClearing = state == State.CLEARING && !stateTimer.hasElapsed(CLEAR_TIME);
        yield justFed || stillClearing ? State.CLEARING : State.IDLE;
      }
    };
  }

  private void applyOutput() {
    switch (state) {
      case DISABLED, FAULT, IDLE -> io.stop();
      case FEEDING -> {
        io.setSpindexerVoltage(SPINDEXER_FEED_VOLTAGE);
        io.setKickerVoltage(KICKER_FEED_VOLTAGE);
      }
      case CLEARING -> {
        io.setSpindexerVoltage(Volts.zero());
        io.setKickerVoltage(KICKER_CLEAR_VOLTAGE);
      }
      case EJECTING -> {
        io.setSpindexerVoltage(SPINDEXER_EJECT_VOLTAGE);
        io.setKickerVoltage(KICKER_EJECT_VOLTAGE);
      }
      case SYSID -> {
        // The SysId command drives one motor; the other stays neutral.
      }
    }
  }

  private void runSysIdVoltage(Motor motor, org.wpilib.units.measure.Voltage voltage) {
    sysIdMotor = motor;
    if (motor == Motor.SPINDEXER) {
      io.setSpindexerVoltage(voltage);
      io.setKickerVoltage(Volts.zero());
    } else {
      io.setKickerVoltage(voltage);
      io.setSpindexerVoltage(Volts.zero());
    }
  }
}
```

- [ ] **Step 2: Build** — expected `BUILD SUCCESSFUL`.
- [ ] **Step 3: Commit** — message `Indexer`.

---
### Task 4: Turret shooter (2026 REBUILT) — aim solver + coordinator

**Files:**
- Modify (full replacement): `src/main/java/frc/robot/subsystems/shooter/ShotMap.java`
- Modify (scripted edits, Step 2): `src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java`, `src/main/java/frc/robot/subsystems/turret/Turret.java`
- Create in `src/main/java/frc/robot/turretshooter/`: `TurretShooterConstants.java`, `AimSolver.java`, `TurretShooter.java`

**Interfaces:**
- Consumes: Phase 1 `Turret` (`setTrackingSupplier(Supplier<Rotation2d>, Supplier<AngularVelocity>)`, `setGoal(Turret.Goal.TRACKING)`, `atGoal()`), `Flywheel` (`setTrackingSupplier`, `setGoal`, `atSpeed()`, `getState()`), `Hood` (`setTrackingSupplier`, `setGoal`, `atGoal()`); Task 3 `Indexer`; Task 1 `AllianceFlip`, `Constants.FIELD`.
- Produces: `ShotMap.ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight)`, `ShotMap.put(Distance, AngularVelocity, Angle, Time)`, `minDistance()`, `maxDistance()`; `Turret.isTargetReachable()`; `AimSolver.AimSolution(Rotation2d turretAngle, Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle, AngularVelocity yawRate, Translation2d virtualTarget, boolean valid)`, `AimSolver.solve(Pose2d, ChassisVelocities, Translation2d)`; `TurretShooter(Turret, Flywheel, Hood, Indexer, Supplier<Pose2d>, Supplier<ChassisVelocities>, Supplier<Translation2d>)`, `TurretShooter.Request {IDLE, AIM, SHOOT}`, `TurretShooter.State {IDLE, AIMING, READY, FEEDING, NO_SHOT}`, `setRequest`, `getRequest`, `getState`, `getSolution`, `isReady()`, `Command request(Request)`; `TurretShooterConstants.BLUE_HUB`.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/shooter/ShotMap.java`
```java
package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Interpolating lookup from distance to target to flywheel speed, hood angle, and time of flight.
 * Time of flight drives shoot-on-the-move lead; measure it (video or timing gates), since a table
 * of zeros turns the lead off.
 */
public final class ShotMap {
  /** One shot setpoint. */
  public record ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {}

  private final InterpolatingDoubleTreeMap speedRpmByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap hoodDegreesByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap tofSecondsByMeters = new InterpolatingDoubleTreeMap();
  private double minMeters = Double.POSITIVE_INFINITY;
  private double maxMeters = Double.NEGATIVE_INFINITY;

  /** Adds a measured shot. Returns this map for chaining. */
  public ShotMap put(
      Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {
    double meters = distance.in(Meters);
    speedRpmByMeters.put(meters, flywheelSpeed.in(RPM));
    hoodDegreesByMeters.put(meters, hoodAngle.in(Degrees));
    tofSecondsByMeters.put(meters, timeOfFlight.in(Seconds));
    minMeters = Math.min(minMeters, meters);
    maxMeters = Math.max(maxMeters, meters);
    return this;
  }

  /** Interpolated shot for a distance (clamped to the measured range). */
  public ShotParameters get(Distance distance) {
    double meters = distance.in(Meters);
    return new ShotParameters(
        RPM.of(speedRpmByMeters.get(meters)),
        Degrees.of(hoodDegreesByMeters.get(meters)),
        Seconds.of(tofSecondsByMeters.get(meters)));
  }

  /** Shortest measured distance. */
  public Distance minDistance() {
    return Meters.of(minMeters);
  }

  /** Longest measured distance. */
  public Distance maxDistance() {
    return Meters.of(maxMeters);
  }
}
```

File: `src/main/java/frc/robot/turretshooter/TurretShooterConstants.java`
```java
package frc.robot.turretshooter;

import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.*;

/** Turret shooter constants (2026 REBUILT). PLACEHOLDER VALUES beyond the 2026 geometry. */
public final class TurretShooterConstants {
  private TurretShooterConstants() {}

  /** 2026 hub width. */
  public static final Distance HUB_WIDTH = Inches.of(47.0);

  /**
   * Blue hub center: AprilTag 26 (on the hub's near face) plus half the hub width, at the field's
   * center line, as in 2064's 2026 FieldConstants. Flip with {@code AllianceFlip} for red.
   */
  public static final Translation2d BLUE_HUB =
      new Translation2d(
          Constants.FIELD.getTagPose(26).orElseThrow().getX() + HUB_WIDTH.in(Meters) / 2.0,
          Constants.FIELD.getFieldWidth() / 2.0);

  /** Turret axis relative to robot center (2026 ROBOT_CENTER_TO_SHOOTER translation). */
  public static final Translation2d TURRET_OFFSET =
      new Translation2d(Inches.of(-5.375), Inches.of(-1.25));

  /**
   * Direction of turret angle zero relative to robot forward. The Phase 1 turret uses 0 = robot
   * forward; 2064's 2026 turret was mounted with zero facing robot left (90 degrees).
   */
  public static final Rotation2d TURRET_ZERO = Rotation2d.ZERO;

  /** Pose latency compensation (2026 value). */
  public static final Time LATENCY = Seconds.of(0.06);

  /** Shoot-on-the-move: virtual target iterations and convergence. */
  public static final int ITERATIONS = 10;

  public static final Distance CONVERGENCE_TOLERANCE = Centimeters.of(1.0);
  /** Below this turret speed the lead is skipped (2026 value). */
  public static final LinearVelocity MIN_LEAD_SPEED = MetersPerSecond.of(0.05);
}
```

File: `src/main/java/frc/robot/turretshooter/AimSolver.java`
```java
package frc.robot.turretshooter;

import static org.wpilib.units.Units.*;

import frc.robot.subsystems.shooter.ShotMap;
import frc.robot.subsystems.shooter.ShotMap.ShotParameters;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/**
 * Field-relative aiming with shoot-on-the-move (pure math, no hardware).
 *
 * <ol>
 *   <li>Turret field position = robot position + turret offset rotated by heading, pushed forward
 *       by the turret's velocity × latency.
 *   <li>Turret velocity = robot velocity + yaw rate × offset (tangential term); ignored when slow.
 *   <li>Virtual target = target − velocity × time of flight, iterated until the distance settles
 *       (the note leaves the turret carrying the robot's velocity, so aim where the target will
 *       appear to be).
 *   <li>Turret angle, flywheel speed, and hood angle come from the virtual target and the shot
 *       map. The solution is invalid if the distance is outside the shot map or did not converge.
 * </ol>
 */
public final class AimSolver {
  /**
   * @param turretAngle robot-relative turret angle (turret-zero convention applied)
   * @param distance distance to the virtual target
   * @param yawRate robot yaw rate, for the turret's counter-rotation feedforward
   * @param virtualTarget field position actually aimed at
   */
  public record AimSolution(
      Rotation2d turretAngle,
      Distance distance,
      AngularVelocity flywheelSpeed,
      Angle hoodAngle,
      AngularVelocity yawRate,
      Translation2d virtualTarget,
      boolean valid) {
    /** A solution that never allows a shot. */
    public static AimSolution none() {
      return new AimSolution(
          Rotation2d.ZERO,
          Meters.zero(),
          RPM.zero(),
          Degrees.zero(),
          RadiansPerSecond.zero(),
          Translation2d.ZERO,
          false);
    }
  }

  private final ShotMap shotMap;
  private final Translation2d turretOffset;
  private final Rotation2d turretZero;
  private final double latencySeconds;
  private final int iterations;
  private final double toleranceMeters;
  private final double minLeadSpeed;

  public AimSolver(
      ShotMap shotMap,
      Translation2d turretOffset,
      Rotation2d turretZero,
      Time latency,
      int iterations,
      Distance convergenceTolerance,
      LinearVelocity minLeadSpeed) {
    this.shotMap = shotMap;
    this.turretOffset = turretOffset;
    this.turretZero = turretZero;
    this.latencySeconds = latency.in(Seconds);
    this.iterations = iterations;
    this.toleranceMeters = convergenceTolerance.in(Meters);
    this.minLeadSpeed = minLeadSpeed.in(MetersPerSecond);
  }

  /**
   * @param robotPose robot field pose
   * @param fieldVelocity robot velocity in the field frame
   * @param target field position to hit (already alliance-flipped)
   */
  public AimSolution solve(Pose2d robotPose, ChassisVelocities fieldVelocity, Translation2d target) {
    Rotation2d heading = robotPose.getRotation();
    Translation2d mount = turretOffset.rotateBy(heading);

    double vx = fieldVelocity.vx - fieldVelocity.omega * mount.getY();
    double vy = fieldVelocity.vy + fieldVelocity.omega * mount.getX();
    if (Math.hypot(vx, vy) < minLeadSpeed) {
      vx = 0.0;
      vy = 0.0;
    }
    Translation2d velocity = new Translation2d(vx, vy);
    Translation2d turretPosition =
        robotPose.getTranslation().plus(mount).plus(velocity.times(latencySeconds));

    Translation2d virtualTarget = target;
    double distance = target.getDistance(turretPosition);
    boolean converged = false;
    for (int i = 0; i < iterations; i++) {
      double timeOfFlight = shotMap.get(Meters.of(distance)).timeOfFlight().in(Seconds);
      virtualTarget = target.minus(velocity.times(timeOfFlight));
      double next = virtualTarget.getDistance(turretPosition);
      boolean settled = Math.abs(next - distance) < toleranceMeters;
      distance = next;
      if (settled) {
        converged = true;
        break;
      }
    }

    Translation2d toTarget = virtualTarget.minus(turretPosition);
    Rotation2d fieldBearing = new Rotation2d(Math.atan2(toTarget.getY(), toTarget.getX()));
    Rotation2d turretAngle = fieldBearing.minus(heading).minus(turretZero);

    ShotParameters shot = shotMap.get(Meters.of(distance));
    boolean inRange =
        distance >= shotMap.minDistance().in(Meters) && distance <= shotMap.maxDistance().in(Meters);
    return new AimSolution(
        turretAngle,
        Meters.of(distance),
        shot.flywheelSpeed(),
        shot.hoodAngle(),
        RadiansPerSecond.of(fieldVelocity.omega),
        virtualTarget,
        converged && inRange);
  }
}
```

File: `src/main/java/frc/robot/turretshooter/TurretShooter.java`
```java
package frc.robot.turretshooter;

import static frc.robot.turretshooter.TurretShooterConstants.*;

import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.turret.Turret;
import frc.robot.turretshooter.AimSolver.AimSolution;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * 2026 REBUILT turret shooter: coordinates the turret, flywheel, hood, and indexer around one aim
 * solution per loop.
 *
 * <ul>
 *   <li>{@code IDLE}: not requested; flywheel idle, hood stowed, indexer idle (turret still
 *       tracks).
 *   <li>{@code NO_SHOT}: requested, but the solution is invalid or the turret cannot reach it.
 *   <li>{@code AIMING}: spinning up and tracking.
 *   <li>{@code READY}: turret and hood at goal, flywheel at speed (request {@code AIM}).
 *   <li>{@code FEEDING}: request {@code SHOOT} and ready; keeps feeding through flywheel dips
 *       between shots, stops if the turret or hood leave tolerance.
 * </ul>
 *
 * <p>Mechanism goals are only set on state changes; their tracking suppliers read the latest
 * solution.
 */
public class TurretShooter implements Mechanism {
  public enum Request {
    IDLE,
    /** Track and spin up without feeding. */
    AIM,
    SHOOT
  }

  public enum State {
    IDLE,
    AIMING,
    READY,
    FEEDING,
    NO_SHOT
  }

  private final Turret turret;
  private final Flywheel flywheel;
  private final Hood hood;
  private final Indexer indexer;
  private final Supplier<Pose2d> robotPose;
  private final Supplier<ChassisVelocities> fieldVelocity;
  private final Supplier<Translation2d> target;
  private final AimSolver aimSolver =
      new AimSolver(
          ShooterConstants.SHOT_MAP,
          TURRET_OFFSET,
          TURRET_ZERO,
          LATENCY,
          ITERATIONS,
          CONVERGENCE_TOLERANCE,
          MIN_LEAD_SPEED);

  private AimSolution solution = AimSolution.none();
  private Request request = Request.IDLE;
  private State state = null;

  /**
   * @param robotPose robot field pose (from the drive)
   * @param fieldVelocity robot field-relative velocity (from the drive)
   * @param target field position to hit, already flipped for the alliance
   */
  public TurretShooter(
      Turret turret,
      Flywheel flywheel,
      Hood hood,
      Indexer indexer,
      Supplier<Pose2d> robotPose,
      Supplier<ChassisVelocities> fieldVelocity,
      Supplier<Translation2d> target) {
    this.turret = turret;
    this.flywheel = flywheel;
    this.hood = hood;
    this.indexer = indexer;
    this.robotPose = robotPose;
    this.fieldVelocity = fieldVelocity;
    this.target = target;

    turret.setTrackingSupplier(() -> solution.turretAngle(), () -> solution.yawRate());
    flywheel.setTrackingSupplier(() -> solution.flywheelSpeed());
    hood.setTrackingSupplier(() -> solution.hoodAngle());
    turret.setGoal(Turret.Goal.TRACKING);

    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setRequest(Request newRequest) {
    request = newRequest;
  }

  public Request getRequest() {
    return request;
  }

  public State getState() {
    return state;
  }

  public AimSolution getSolution() {
    return solution;
  }

  /** Ready to shoot (or already shooting). */
  public boolean isReady() {
    return state == State.READY || state == State.FEEDING;
  }

  /** Holds a request while the command runs, then returns to IDLE. */
  public Command request(Request desired) {
    return run(coroutine -> {
          setRequest(desired);
          coroutine.park();
        })
        .whenExited(() -> setRequest(Request.IDLE))
        .named("TurretShooter " + desired);
  }

  private void periodic() {
    solution = aimSolver.solve(robotPose.get(), fieldVelocity.get(), target.get());

    State next = nextState();
    if (next != state) {
      enter(next);
      state = next;
    }

    Logger.recordOutput("TurretShooter/State", state);
    Logger.recordOutput("TurretShooter/Request", request);
    Logger.recordOutput("TurretShooter/SolutionValid", solution.valid());
    Logger.recordOutputMeasure("TurretShooter/Distance", solution.distance());
    Logger.recordOutput(
        "TurretShooter/VirtualTarget", new Pose2d(solution.virtualTarget(), solution.turretAngle()));
  }

  private State nextState() {
    if (request == Request.IDLE) {
      return State.IDLE;
    }
    if (!solution.valid() || !turret.isTargetReachable()) {
      return State.NO_SHOT;
    }
    boolean aimed = turret.atGoal() && hood.atGoal();
    if (state == State.FEEDING && request == Request.SHOOT && aimed) {
      var flywheelState = flywheel.getState();
      if (flywheelState == Flywheel.State.AT_SPEED
          || flywheelState == Flywheel.State.RECOVERING) {
        return State.FEEDING;
      }
    }
    if (!aimed || !flywheel.atSpeed()) {
      return State.AIMING;
    }
    return request == Request.SHOOT ? State.FEEDING : State.READY;
  }

  private void enter(State next) {
    switch (next) {
      case IDLE -> {
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
        indexer.setGoal(Indexer.Goal.IDLE);
      }
      case NO_SHOT, AIMING, READY -> {
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
        indexer.setGoal(Indexer.Goal.IDLE);
      }
      case FEEDING -> {
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
        indexer.setGoal(Indexer.Goal.FEED);
      }
    }
  }
}
```

- [ ] **Step 2: Apply the scripted edits** (shot map gains times of flight; turret exposes reachability)

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets && python3 -I - <<'PY'
import pathlib
p = pathlib.Path("src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java")
s = p.read_text()
for meters, tof in [("1.5", "0.55"), ("2.5", "0.75"), ("3.5", "0.95"), ("4.5", "1.15"), ("5.5", "1.35")]:
    old_start = f".put(Meters.of({meters}), RPM.of("
    i = s.index(old_start); j = s.index("))", s.index("Degrees.of(", i)) + 1
    s = s[:j] + f", Seconds.of({tof})" + s[j:]
s = s.replace("/** Distance to target → flywheel speed and hood angle. Example 2026-style points. */",
              "/**\n   * Distance to target → flywheel speed, hood angle, time of flight. Example 2026-style points;\n   * the times of flight are placeholders and must be measured.\n   */")
p.write_text(s)

p = pathlib.Path("src/main/java/frc/robot/subsystems/turret/Turret.java")
s = p.read_text()
s = s.replace("  private boolean atGoal = false;\n", "  private boolean atGoal = false;\n  private boolean targetReachable = true;\n", 1)
s = s.replace("    WrapResult target = target();\n", "    WrapResult target = target();\n    targetReachable = target.reachable();\n", 1)
s = s.replace("  public SysIdRoutine getSysIdRoutine() {", "  /** Whether the last target was inside the travel limits. */\n  public boolean isTargetReachable() {\n    return targetReachable;\n  }\n\n  public SysIdRoutine getSysIdRoutine() {", 1)
p.write_text(s)
PY
grep -n "Seconds.of" src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java | head; grep -n "targetReachable" src/main/java/frc/robot/subsystems/turret/Turret.java
```

Expected: five `put(...)` lines each ending in `Seconds.of(...)`; three `targetReachable` lines in `Turret.java`.

- [ ] **Step 3: Build** — the Phase 1 `Superstructure` still compiles (it only reads `flywheelSpeed()`/`hoodAngle()`). Expected `BUILD SUCCESSFUL`.
- [ ] **Step 4: jshell spot check (not committed)** — with the build classes on the classpath, solve for a robot 3 m from the target driving sideways at 2 m/s: the virtual target must be offset opposite the velocity by ≈ v × tof (2 × ~0.9 s ≈ 1.8 m) and `valid` true; at 9 m `valid` must be false.
- [ ] **Step 5: Commit** — message `Turret Shooter`.

---
### Task 5: Pivoting elevator (2025 Reefscape) — pivot + telescope + wrist

**Files:**
- Create in `src/main/java/frc/robot/subsystems/pivotelevator/`: `PivotElevatorConstants.java`, `PivotElevatorKinematics.java`, `PivotElevatorDynamics.java`, `PivotElevatorIO.java`, `PivotElevatorIOTalonFX.java`, `PivotElevatorIOSim.java`, `PivotElevator.java`

**Interfaces:**
- Consumes: Task 2/Phase 1 lib (`StallDetector`, `SysIdRoutine`, `PhoenixUtil`).
- Produces: `PivotElevatorKinematics.JointPose(Angle pivot, Distance extension, Angle wrist)`; `PivotElevatorKinematics(Distance retractedLength, Distance maxExtension, Distance maxHeight, Distance maxReach)` with `Translation2d wristPoint(JointPose)`, `Angle endEffectorAngle(JointPose)`, `Optional<JointPose> inverse(Translation2d, Angle)`, `Distance maxExtension(Angle pivot)`; `PivotElevatorDynamics.JointVoltages(Voltage pivot, Voltage telescope, Voltage wrist)`, `gravityFeedforward(Angle, Distance, Angle)`, `double[] simulate(double[] state, double pivotVolts, double telescopeVolts, double wristVolts, double dt)`; `new PivotElevator(PivotElevatorIO)`, `PivotElevator.Goal {STOW, CORAL_STATION, GROUND_INTAKE, L1, L2, L3, L4, LOWER_ALGAE, UPPER_ALGAE, PROCESSOR, BARGE, TRACKING}`, `PivotElevator.State {DISABLED, FAULT, HOMING, MOVING, RETRACTING, SWINGING, EXTENDING, AT_GOAL, JAMMED, SYSID}`, `setGoal`, `setTrackingSupplier(Supplier<Translation2d>, Supplier<Angle>)`, `getGoal`, `getState`, `atGoal`, `JointPose getPose()`, `Translation2d getWristPoint()`, `Distance getMaxExtension()`, `getPivotSysIdRoutine()`, `getTelescopeSysIdRoutine()`, `getWristSysIdRoutine()`, `goTo`, `hold`, `rehome`, `sysIdAll`.

Geometry: pivot from horizontal; extension beyond fully retracted; wrist relative to the telescope axis; wrist point (x forward, z up) relative to the pivot axis.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorConstants.java`
```java
package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Pivoting elevator constants, sized for a 2025 Reefscape pivot + telescope + wrist (2910 2025
 * style). Pivot angle is from horizontal; extension is beyond fully retracted; wrist angle is
 * relative to the telescope. PLACEHOLDER VALUES: measure masses from CAD and tune on the robot.
 */
public final class PivotElevatorConstants {
  private PivotElevatorConstants() {}

  public static final CANBus BUS = Constants.CAN.CANIVORE;
  public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
  public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);

  // ---------------------------------------------------------------- hardware
  public static final int PIVOT_LEADER_ID = 45;
  public static final int PIVOT_FOLLOWER_ID = 46;
  public static final int PIVOT_CANCODER_ID = 47;
  public static final int TELESCOPE_LEADER_ID = 48;
  public static final int TELESCOPE_FOLLOWER_ID = 49;
  public static final int WRIST_ID = 50;
  public static final int WRIST_CANCODER_ID = 51;

  public static final boolean PIVOT_INVERTED = false;
  public static final boolean PIVOT_FOLLOWER_OPPOSED = true;
  public static final boolean PIVOT_CANCODER_CLOCKWISE_POSITIVE = false;
  /** Set so the pivot CANcoder reads 0 with the telescope level. */
  public static final Angle PIVOT_CANCODER_OFFSET = Rotations.of(0.0);

  public static final boolean TELESCOPE_INVERTED = false;
  public static final boolean TELESCOPE_FOLLOWER_OPPOSED = true;

  public static final boolean WRIST_INVERTED = false;
  public static final boolean WRIST_CANCODER_CLOCKWISE_POSITIVE = false;
  /** Set so the wrist CANcoder reads 0 with the end effector in line with the telescope. */
  public static final Angle WRIST_CANCODER_OFFSET = Rotations.of(0.0);

  // ---------------------------------------------------------------- gearing
  /** Motor rotations per pivot rotation. */
  public static final double PIVOT_GEAR_RATIO = 120.0;
  /** Motor rotations per telescope drum rotation. */
  public static final double TELESCOPE_GEAR_RATIO = 5.0;

  public static final Distance TELESCOPE_DRUM_RADIUS = Inches.of(0.75);
  /** Extension per drum rotation (multiply by stage count for cascade rigging). */
  public static final Distance TELESCOPE_DISTANCE_PER_ROTATION =
      Meters.of(2.0 * Math.PI * TELESCOPE_DRUM_RADIUS.in(Meters));
  /** Motor rotations per wrist rotation. */
  public static final double WRIST_GEAR_RATIO = 40.0;

  // ---------------------------------------------------------------- range and geometry
  public static final Angle PIVOT_MIN = Degrees.of(-5.0);
  public static final Angle PIVOT_MAX = Degrees.of(100.0);
  public static final Distance MAX_EXTENSION = Inches.of(50.0);
  public static final Angle WRIST_MIN = Degrees.of(-120.0);
  public static final Angle WRIST_MAX = Degrees.of(120.0);

  /** Pivot axis to wrist axis with the telescope fully retracted. */
  public static final Distance RETRACTED_LENGTH = Inches.of(30.0);
  /** Highest the wrist axis may go above the pivot axis (height limit). */
  public static final Distance MAX_HEIGHT = Inches.of(80.0);
  /** Farthest the wrist axis may go in front of or behind the pivot axis (extension limit). */
  public static final Distance MAX_REACH = Inches.of(46.0);

  // ---------------------------------------------------------------- safety sequencing
  /** Pivot moves larger than this retract the telescope first. */
  public static final Angle SWING_THRESHOLD = Degrees.of(25.0);
  /** Extension used while swinging. */
  public static final Distance SAFE_EXTENSION = Inches.of(2.0);
  /** Wrist angle used while swinging. */
  public static final Angle WRIST_TUCK = Degrees.of(0.0);

  // ---------------------------------------------------------------- masses (for feedforward/sim)
  /** Fixed outer stage that only rotates with the pivot. */
  public static final Mass BASE_MASS = Pounds.of(6.0);

  public static final Distance BASE_COM = Inches.of(15.0);
  public static final MomentOfInertia BASE_MOI = KilogramSquareMeters.of(0.4);
  /** Moving telescope stage; its CoM moves out with the extension. */
  public static final Mass CARRIAGE_MASS = Pounds.of(5.0);

  public static final Distance CARRIAGE_COM = Inches.of(20.0);
  /** Wrist plus end effector. */
  public static final Mass WRIST_MASS = Pounds.of(8.0);
  /** Wrist axis to wrist + end effector CoM. */
  public static final Distance WRIST_COM = Inches.of(6.0);

  public static final MomentOfInertia WRIST_MOI = KilogramSquareMeters.of(0.05);

  public static final DCMotor PIVOT_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final DCMotor TELESCOPE_MOTORS = DCMotor.getKrakenX60Foc(2);
  public static final DCMotor WRIST_MOTOR = DCMotor.getKrakenX44Foc(1);

  // ---------------------------------------------------------------- current limits
  public static final Current PIVOT_STATOR_LIMIT = Amps.of(80.0);
  public static final Current TELESCOPE_STATOR_LIMIT = Amps.of(80.0);
  public static final Current WRIST_STATOR_LIMIT = Amps.of(40.0);
  public static final Current SUPPLY_LIMIT = Amps.of(50.0);

  // ---------------------------------------------------------------- gains (no kG; see dynamics)
  public static final double PIVOT_KS = 0.20; // volts
  public static final double PIVOT_KV = 14.0; // volts per (rot/s)
  public static final double PIVOT_KA = 0.30;
  public static final double PIVOT_KP = 90.0;
  public static final double PIVOT_KD = 4.0;
  public static final double TELESCOPE_KS = 0.15; // volts
  public static final double TELESCOPE_KV = 5.0; // volts per (m/s)
  public static final double TELESCOPE_KA = 0.10;
  public static final double TELESCOPE_KP = 40.0;
  public static final double TELESCOPE_KD = 1.0;
  public static final double WRIST_KS = 0.10; // volts
  public static final double WRIST_KV = 3.8; // volts per (rot/s)
  public static final double WRIST_KA = 0.05;
  public static final double WRIST_KP = 60.0;
  public static final double WRIST_KD = 1.5;

  public static final AngularVelocity PIVOT_CRUISE_VELOCITY = RotationsPerSecond.of(0.4);
  public static final AngularAcceleration PIVOT_ACCELERATION = RotationsPerSecondPerSecond.of(1.2);
  public static final LinearVelocity TELESCOPE_CRUISE_VELOCITY = MetersPerSecond.of(2.0);
  public static final LinearAcceleration TELESCOPE_ACCELERATION = MetersPerSecondPerSecond.of(8.0);
  public static final AngularVelocity WRIST_CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
  public static final AngularAcceleration WRIST_ACCELERATION = RotationsPerSecondPerSecond.of(5.0);

  // ---------------------------------------------------------------- state machine
  public static final Angle PIVOT_TOLERANCE = Degrees.of(1.5);
  public static final Distance TELESCOPE_TOLERANCE = Inches.of(0.5);
  public static final Angle WRIST_TOLERANCE = Degrees.of(2.0);
  public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
  /** Longest a single motion sub-state may take before declaring a jam. */
  public static final Time MOVE_TIMEOUT = Seconds.of(3.0);

  public static final AngularVelocity PIVOT_STALL_VELOCITY = DegreesPerSecond.of(2.0);
  public static final LinearVelocity TELESCOPE_STALL_VELOCITY = InchesPerSecond.of(0.5);
  public static final AngularVelocity WRIST_STALL_VELOCITY = DegreesPerSecond.of(3.0);
  public static final Current PIVOT_JAM_CURRENT = Amps.of(70.0);
  public static final Current TELESCOPE_JAM_CURRENT = Amps.of(70.0);
  public static final Current WRIST_JAM_CURRENT = Amps.of(35.0);
  public static final Time JAM_DEBOUNCE = Seconds.of(0.5);

  // Telescope homing (retract into the hardstop until it stalls)
  public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
  public static final Current HOMING_CURRENT = Amps.of(25.0);
  public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
  public static final Time HOMING_TIMEOUT = Seconds.of(4.0);

  // ---------------------------------------------------------------- SysId
  public static final SysIdRoutine.Config PIVOT_SYSID =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3.0), Seconds.of(10.0));
  public static final SysIdRoutine.Config TELESCOPE_SYSID =
      new SysIdRoutine.Config(Volts.of(1.0).per(Second), Volts.of(4.0), Seconds.of(8.0));
  public static final SysIdRoutine.Config WRIST_SYSID =
      new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2.0), Seconds.of(8.0));
  public static final Angle PIVOT_SYSID_MARGIN = Degrees.of(10.0);
  public static final Distance TELESCOPE_SYSID_MARGIN = Inches.of(4.0);
  public static final Angle WRIST_SYSID_MARGIN = Degrees.of(15.0);

  // ---------------------------------------------------------------- simulation
  public static final Angle SIM_STARTING_PIVOT = Degrees.of(85.0);
  public static final Angle SIM_STARTING_WRIST = Degrees.of(0.0);
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorKinematics.java`
```java
package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Polar kinematics for a pivot carrying a telescope with a wrist. The wrist point is the wrist
 * axis, (x forward, z up) from the pivot axis, stored in a Translation2d as (x, y = z).
 */
public final class PivotElevatorKinematics {
  /** Pivot from horizontal, extension beyond fully retracted, wrist relative to the telescope. */
  public record JointPose(Angle pivot, Distance extension, Angle wrist) {}

  private final double retractedLength;
  private final double maxExtension;
  private final double maxHeight;
  private final double maxReach;

  public PivotElevatorKinematics(
      Distance retractedLength, Distance maxExtension, Distance maxHeight, Distance maxReach) {
    this.retractedLength = retractedLength.in(Meters);
    this.maxExtension = maxExtension.in(Meters);
    this.maxHeight = maxHeight.in(Meters);
    this.maxReach = maxReach.in(Meters);
  }

  public Translation2d wristPoint(JointPose pose) {
    double length = retractedLength + pose.extension().in(Meters);
    double pivot = pose.pivot().in(Radians);
    return new Translation2d(length * Math.cos(pivot), length * Math.sin(pivot));
  }

  /** End-effector angle from horizontal. */
  public Angle endEffectorAngle(JointPose pose) {
    return Radians.of(pose.pivot().in(Radians) + pose.wrist().in(Radians));
  }

  /** Joint pose that puts the wrist axis at a point with the end effector at an angle. */
  public Optional<JointPose> inverse(Translation2d wristPoint, Angle endEffectorAngle) {
    double pivot = Math.atan2(wristPoint.getY(), wristPoint.getX());
    double extension = Math.hypot(wristPoint.getX(), wristPoint.getY()) - retractedLength;
    if (extension < 0.0 || extension > maxExtension) {
      return Optional.empty();
    }
    return Optional.of(
        new JointPose(
            Radians.of(pivot),
            Meters.of(extension),
            Radians.of(endEffectorAngle.in(Radians) - pivot)));
  }

  /** Largest extension that keeps the wrist axis inside the height and reach limits. */
  public Distance maxExtension(Angle pivot) {
    double radians = pivot.in(Radians);
    double sin = Math.sin(radians);
    double cos = Math.abs(Math.cos(radians));
    double length = retractedLength + maxExtension;
    if (sin > 1e-6) {
      length = Math.min(length, maxHeight / sin);
    }
    if (cos > 1e-6) {
      length = Math.min(length, maxReach / cos);
    }
    return Meters.of(Math.max(0.0, length - retractedLength));
  }
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorDynamics.java`
```java
package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

/**
 * Gravity feedforward and a coupled physics model for the pivoting elevator.
 *
 * <p>Gravity: telescope force = (m_carriage + m_wrist)·g·sin(pivot); pivot torque =
 * g·[(m_base·r_base + m_carriage·(r_carriage + ext) + m_wrist·(L0 + ext))·cos(pivot) +
 * m_wrist·r_wrist·cos(pivot + wrist)]; wrist torque = m_wrist·g·r_wrist·cos(pivot + wrist).
 *
 * <p>The simulation lets pivot inertia grow with extension but omits Coriolis/centrifugal cross
 * terms; it is good for checking sequencing and state logic, not for tuning.
 */
public final class PivotElevatorDynamics {
  /** Feedforward voltages for the three joints. */
  public record JointVoltages(Voltage pivot, Voltage telescope, Voltage wrist) {}

  private static final double GRAVITY = 9.80665;
  private static final int SIM_SUBSTEPS = 10;

  private final double baseMass = BASE_MASS.in(Kilograms);
  private final double baseCom = BASE_COM.in(Meters);
  private final double baseMoi = BASE_MOI.in(KilogramSquareMeters);
  private final double carriageMass = CARRIAGE_MASS.in(Kilograms);
  private final double carriageCom = CARRIAGE_COM.in(Meters);
  private final double wristMass = WRIST_MASS.in(Kilograms);
  private final double wristCom = WRIST_COM.in(Meters);
  private final double wristMoi = WRIST_MOI.in(KilogramSquareMeters);
  private final double retracted = RETRACTED_LENGTH.in(Meters);
  private final double drumRadius = TELESCOPE_DISTANCE_PER_ROTATION.in(Meters) / (2.0 * Math.PI);

  /** Voltages that hold all three joints still against gravity. */
  public JointVoltages gravityFeedforward(Angle pivot, Distance extension, Angle wrist) {
    double[] load = gravity(pivot.in(Radians), extension.in(Meters), wrist.in(Radians));
    return new JointVoltages(
        Volts.of(PIVOT_MOTORS.getVoltage(load[0] / PIVOT_GEAR_RATIO, 0.0)),
        Volts.of(TELESCOPE_MOTORS.getVoltage(load[1] * drumRadius / TELESCOPE_GEAR_RATIO, 0.0)),
        Volts.of(WRIST_MOTOR.getVoltage(load[2] / WRIST_GEAR_RATIO, 0.0)));
  }

  /**
   * Advances the model by dt with RK4, clamping at the joint limits.
   *
   * @param state {pivot rad, extension m, wrist rad, pivot rad/s, extension m/s, wrist rad/s}
   */
  public double[] simulate(
      double[] state, double pivotVolts, double telescopeVolts, double wristVolts, double dt) {
    double h = dt / SIM_SUBSTEPS;
    double[] x = state.clone();
    double[] volts = {pivotVolts, telescopeVolts, wristVolts};
    for (int i = 0; i < SIM_SUBSTEPS; i++) {
      double[] k1 = derivative(x, volts);
      double[] k2 = derivative(add(x, k1, h / 2.0), volts);
      double[] k3 = derivative(add(x, k2, h / 2.0), volts);
      double[] k4 = derivative(add(x, k3, h), volts);
      for (int j = 0; j < 6; j++) {
        x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
      }
      clamp(x, 0, 3, PIVOT_MIN.in(Radians), PIVOT_MAX.in(Radians));
      clamp(x, 1, 4, 0.0, MAX_EXTENSION.in(Meters));
      clamp(x, 2, 5, WRIST_MIN.in(Radians), WRIST_MAX.in(Radians));
    }
    return x;
  }

  /** {pivot torque N·m, telescope force N, wrist torque N·m} needed to hold against gravity. */
  private double[] gravity(double pivot, double extension, double wrist) {
    double wristTerm = wristMass * wristCom * Math.cos(pivot + wrist);
    double armTerm =
        (baseMass * baseCom
                + carriageMass * (carriageCom + extension)
                + wristMass * (retracted + extension))
            * Math.cos(pivot);
    return new double[] {
      GRAVITY * (armTerm + wristTerm),
      (carriageMass + wristMass) * GRAVITY * Math.sin(pivot),
      GRAVITY * wristTerm
    };
  }

  private double[] derivative(double[] x, double[] volts) {
    double pivot = x[0];
    double extension = x[1];
    double wrist = x[2];
    double pivotRate = x[3];
    double extensionRate = x[4];
    double wristRate = x[5];
    double[] load = gravity(pivot, extension, wrist);

    double reach = retracted + extension;
    double wristInertia = wristMoi + wristMass * wristCom * wristCom;
    double pivotInertia =
        baseMoi
            + carriageMass * Math.pow(carriageCom + extension, 2)
            + wristMass * reach * reach
            + wristInertia;
    double pivotTorque =
        PIVOT_GEAR_RATIO
            * PIVOT_MOTORS.getTorque(PIVOT_MOTORS.getCurrent(pivotRate * PIVOT_GEAR_RATIO, volts[0]));

    double motorSpeed = extensionRate / drumRadius * TELESCOPE_GEAR_RATIO;
    double telescopeForce =
        TELESCOPE_GEAR_RATIO
            * TELESCOPE_MOTORS.getTorque(TELESCOPE_MOTORS.getCurrent(motorSpeed, volts[1]))
            / drumRadius;

    double wristTorque =
        WRIST_GEAR_RATIO
            * WRIST_MOTOR.getTorque(WRIST_MOTOR.getCurrent(wristRate * WRIST_GEAR_RATIO, volts[2]));

    return new double[] {
      pivotRate,
      extensionRate,
      wristRate,
      (pivotTorque - load[0]) / pivotInertia,
      (telescopeForce - load[1]) / (carriageMass + wristMass),
      (wristTorque - load[2]) / wristInertia
    };
  }

  private static double[] add(double[] x, double[] dx, double scale) {
    double[] out = new double[x.length];
    for (int i = 0; i < x.length; i++) {
      out[i] = x[i] + dx[i] * scale;
    }
    return out;
  }

  private static void clamp(double[] x, int position, int velocity, double min, double max) {
    if (x[position] < min) {
      x[position] = min;
      x[velocity] = Math.max(0.0, x[velocity]);
    } else if (x[position] > max) {
      x[position] = max;
      x[velocity] = Math.min(0.0, x[velocity]);
    }
  }
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorIO.java`
```java
package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** Pivoting elevator hardware abstraction. The default methods do nothing (replay IO). */
public interface PivotElevatorIO {
  @AutoLog
  class PivotElevatorIOInputs {
    public boolean pivotLeaderConnected = false;
    public boolean pivotFollowerConnected = false;
    public boolean pivotEncoderConnected = false;
    public boolean telescopeLeaderConnected = false;
    public boolean telescopeFollowerConnected = false;
    public boolean wristConnected = false;
    public boolean wristEncoderConnected = false;
    /** True when the telescope leader rebooted since the last loop (position invalid). */
    public boolean telescopeReset = false;

    public Angle pivotPosition = Radians.zero();
    public AngularVelocity pivotVelocity = RadiansPerSecond.zero();
    public Voltage pivotAppliedVoltage = Volts.zero();
    public Current pivotStatorCurrent = Amps.zero();
    public Temperature pivotTemperature = Celsius.zero();

    public Distance telescopePosition = Meters.zero();
    public LinearVelocity telescopeVelocity = MetersPerSecond.zero();
    public Voltage telescopeAppliedVoltage = Volts.zero();
    public Current telescopeStatorCurrent = Amps.zero();
    public Temperature telescopeTemperature = Celsius.zero();

    public Angle wristPosition = Radians.zero();
    public AngularVelocity wristVelocity = RadiansPerSecond.zero();
    public Voltage wristAppliedVoltage = Volts.zero();
    public Current wristStatorCurrent = Amps.zero();
    public Temperature wristTemperature = Celsius.zero();
  }

  default void updateInputs(PivotElevatorIOInputs inputs) {}

  default void setPivotPosition(Angle angle, Voltage feedforward) {}

  default void setTelescopePosition(Distance extension, Voltage feedforward) {}

  default void setWristPosition(Angle angle, Voltage feedforward) {}

  default void setPivotVoltage(Voltage voltage) {}

  default void setTelescopeVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  default void setWristVoltage(Voltage voltage) {}

  default void resetTelescopePosition(Distance extension) {}

  /** All joints neutral (brake). */
  default void stop() {}
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorIOTalonFX.java`
```java
package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Pivoting elevator hardware: pivot (2 Krakens + fused CANcoder), telescope (2 Krakens, Talon
 * units are meters of extension), wrist (Kraken X44 + fused CANcoder). Motion Magic with FOC and
 * gravity feedforward from {@link PivotElevatorDynamics}.
 */
public class PivotElevatorIOTalonFX implements PivotElevatorIO {
  protected final TalonFX pivotLeader = new TalonFX(PIVOT_LEADER_ID, BUS);
  protected final TalonFX pivotFollower = new TalonFX(PIVOT_FOLLOWER_ID, BUS);
  protected final CANcoder pivotEncoder = new CANcoder(PIVOT_CANCODER_ID, BUS);
  protected final TalonFX telescopeLeader = new TalonFX(TELESCOPE_LEADER_ID, BUS);
  protected final TalonFX telescopeFollower = new TalonFX(TELESCOPE_FOLLOWER_ID, BUS);
  protected final TalonFX wrist = new TalonFX(WRIST_ID, BUS);
  protected final CANcoder wristEncoder = new CANcoder(WRIST_CANCODER_ID, BUS);

  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage telescopeRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage wristRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut pivotVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut telescopeVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut wristVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> pivotPosition = pivotLeader.getPosition();
  private final StatusSignal<AngularVelocity> pivotVelocity = pivotLeader.getVelocity();
  private final StatusSignal<Voltage> pivotVoltage = pivotLeader.getMotorVoltage();
  private final StatusSignal<Current> pivotStator = pivotLeader.getStatorCurrent();
  private final StatusSignal<Temperature> pivotTemp = pivotLeader.getDeviceTemp();
  private final StatusSignal<Angle> telescopePosition = telescopeLeader.getPosition();
  private final StatusSignal<AngularVelocity> telescopeVelocity = telescopeLeader.getVelocity();
  private final StatusSignal<Voltage> telescopeVoltage = telescopeLeader.getMotorVoltage();
  private final StatusSignal<Current> telescopeStator = telescopeLeader.getStatorCurrent();
  private final StatusSignal<Temperature> telescopeTemp = telescopeLeader.getDeviceTemp();
  private final StatusSignal<Angle> wristPosition = wrist.getPosition();
  private final StatusSignal<AngularVelocity> wristVelocity = wrist.getVelocity();
  private final StatusSignal<Voltage> wristVoltage = wrist.getMotorVoltage();
  private final StatusSignal<Current> wristStator = wrist.getStatorCurrent();
  private final StatusSignal<Temperature> wristTemp = wrist.getDeviceTemp();

  public PivotElevatorIOTalonFX() {
    configureEncoder(pivotEncoder, PIVOT_CANCODER_OFFSET, PIVOT_CANCODER_CLOCKWISE_POSITIVE);
    configureEncoder(wristEncoder, WRIST_CANCODER_OFFSET, WRIST_CANCODER_CLOCKWISE_POSITIVE);

    var pivotConfig = baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT);
    pivotConfig.Feedback.FeedbackRemoteSensorID = PIVOT_CANCODER_ID;
    pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    pivotConfig.Feedback.RotorToSensorRatio = PIVOT_GEAR_RATIO;
    pivotConfig.Feedback.SensorToMechanismRatio = 1.0;
    pivotConfig.Slot0.kS = PIVOT_KS;
    pivotConfig.Slot0.kV = PIVOT_KV;
    pivotConfig.Slot0.kA = PIVOT_KA;
    pivotConfig.Slot0.kP = PIVOT_KP;
    pivotConfig.Slot0.kD = PIVOT_KD;
    pivotConfig.MotionMagic.MotionMagicCruiseVelocity = PIVOT_CRUISE_VELOCITY.in(RotationsPerSecond);
    pivotConfig.MotionMagic.MotionMagicAcceleration =
        PIVOT_ACCELERATION.in(RotationsPerSecondPerSecond);
    softLimits(pivotConfig, PIVOT_MIN.in(Rotations), PIVOT_MAX.in(Rotations));
    PhoenixUtil.applyConfig(pivotLeader, pivotConfig);

    var telescopeConfig = baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT);
    telescopeConfig.Feedback.SensorToMechanismRatio =
        TELESCOPE_GEAR_RATIO / TELESCOPE_DISTANCE_PER_ROTATION.in(Meters);
    telescopeConfig.Slot0.kS = TELESCOPE_KS;
    telescopeConfig.Slot0.kV = TELESCOPE_KV;
    telescopeConfig.Slot0.kA = TELESCOPE_KA;
    telescopeConfig.Slot0.kP = TELESCOPE_KP;
    telescopeConfig.Slot0.kD = TELESCOPE_KD;
    telescopeConfig.MotionMagic.MotionMagicCruiseVelocity =
        TELESCOPE_CRUISE_VELOCITY.in(MetersPerSecond);
    telescopeConfig.MotionMagic.MotionMagicAcceleration =
        TELESCOPE_ACCELERATION.in(MetersPerSecondPerSecond);
    softLimits(telescopeConfig, 0.0, MAX_EXTENSION.in(Meters));
    PhoenixUtil.applyConfig(telescopeLeader, telescopeConfig);

    var wristConfig = baseConfig(WRIST_INVERTED, WRIST_STATOR_LIMIT);
    wristConfig.Feedback.FeedbackRemoteSensorID = WRIST_CANCODER_ID;
    wristConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    wristConfig.Feedback.RotorToSensorRatio = WRIST_GEAR_RATIO;
    wristConfig.Feedback.SensorToMechanismRatio = 1.0;
    wristConfig.Slot0.kS = WRIST_KS;
    wristConfig.Slot0.kV = WRIST_KV;
    wristConfig.Slot0.kA = WRIST_KA;
    wristConfig.Slot0.kP = WRIST_KP;
    wristConfig.Slot0.kD = WRIST_KD;
    wristConfig.MotionMagic.MotionMagicCruiseVelocity = WRIST_CRUISE_VELOCITY.in(RotationsPerSecond);
    wristConfig.MotionMagic.MotionMagicAcceleration =
        WRIST_ACCELERATION.in(RotationsPerSecondPerSecond);
    softLimits(wristConfig, WRIST_MIN.in(Rotations), WRIST_MAX.in(Rotations));
    PhoenixUtil.applyConfig(wrist, wristConfig);

    // Followers only mirror their leader; they get current limits and brake mode, no soft limits.
    PhoenixUtil.applyConfig(pivotFollower, baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT));
    PhoenixUtil.applyConfig(
        telescopeFollower, baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT));
    pivotFollower.setControl(
        new Follower(
            PIVOT_LEADER_ID,
            PIVOT_FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    telescopeFollower.setControl(
        new Follower(
            TELESCOPE_LEADER_ID,
            TELESCOPE_FOLLOWER_OPPOSED
                ? MotorAlignmentValue.Opposed
                : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        pivotPosition,
        pivotVelocity,
        pivotVoltage,
        pivotStator,
        telescopePosition,
        telescopeVelocity,
        telescopeVoltage,
        telescopeStator,
        wristPosition,
        wristVelocity,
        wristVoltage,
        wristStator);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, pivotTemp, telescopeTemp, wristTemp);
    // Followers mirror these leader signals; the fused Talons read these CANcoder frames.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        pivotLeader.getDutyCycle(),
        pivotLeader.getTorqueCurrent(),
        telescopeLeader.getDutyCycle(),
        telescopeLeader.getTorqueCurrent(),
        pivotEncoder.getPosition(),
        pivotEncoder.getVelocity(),
        wristEncoder.getPosition(),
        wristEncoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(
        pivotLeader,
        pivotFollower,
        pivotEncoder,
        telescopeLeader,
        telescopeFollower,
        wrist,
        wristEncoder);
  }

  private static TalonFXConfiguration baseConfig(boolean inverted, Current statorLimit) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.StatorCurrentLimit = statorLimit.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  private static void softLimits(TalonFXConfiguration config, double reverse, double forward) {
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forward;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverse;
  }

  private static void configureEncoder(CANcoder encoder, Angle offset, boolean clockwisePositive) {
    var config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = offset.in(Rotations);
    config.MagnetSensor.SensorDirection =
        clockwisePositive
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, config);
  }

  @Override
  public void updateInputs(PivotElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        pivotPosition,
        pivotVelocity,
        pivotVoltage,
        pivotStator,
        pivotTemp,
        telescopePosition,
        telescopeVelocity,
        telescopeVoltage,
        telescopeStator,
        telescopeTemp,
        wristPosition,
        wristVelocity,
        wristVoltage,
        wristStator,
        wristTemp);
    inputs.pivotLeaderConnected = pivotLeader.isConnected();
    inputs.pivotFollowerConnected = pivotFollower.isConnected();
    inputs.pivotEncoderConnected = pivotEncoder.isConnected();
    inputs.telescopeLeaderConnected = telescopeLeader.isConnected();
    inputs.telescopeFollowerConnected = telescopeFollower.isConnected();
    inputs.wristConnected = wrist.isConnected();
    inputs.wristEncoderConnected = wristEncoder.isConnected();
    inputs.telescopeReset = telescopeLeader.hasResetOccurred();

    inputs.pivotPosition = pivotPosition.getValue();
    inputs.pivotVelocity = pivotVelocity.getValue();
    inputs.pivotAppliedVoltage = pivotVoltage.getValue();
    inputs.pivotStatorCurrent = pivotStator.getValue();
    inputs.pivotTemperature = pivotTemp.getValue();

    inputs.telescopePosition = Meters.of(telescopePosition.getValueAsDouble());
    inputs.telescopeVelocity = MetersPerSecond.of(telescopeVelocity.getValueAsDouble());
    inputs.telescopeAppliedVoltage = telescopeVoltage.getValue();
    inputs.telescopeStatorCurrent = telescopeStator.getValue();
    inputs.telescopeTemperature = telescopeTemp.getValue();

    inputs.wristPosition = wristPosition.getValue();
    inputs.wristVelocity = wristVelocity.getValue();
    inputs.wristAppliedVoltage = wristVoltage.getValue();
    inputs.wristStatorCurrent = wristStator.getValue();
    inputs.wristTemperature = wristTemp.getValue();
  }

  @Override
  public void setPivotPosition(Angle angle, Voltage feedforward) {
    pivotLeader.setControl(pivotRequest.withPosition(angle).withFeedForward(feedforward));
  }

  @Override
  public void setTelescopePosition(Distance extension, Voltage feedforward) {
    telescopeLeader.setControl(
        telescopeRequest.withPosition(extension.in(Meters)).withFeedForward(feedforward));
  }

  @Override
  public void setWristPosition(Angle angle, Voltage feedforward) {
    wrist.setControl(wristRequest.withPosition(angle).withFeedForward(feedforward));
  }

  @Override
  public void setPivotVoltage(Voltage voltage) {
    pivotLeader.setControl(pivotVoltageRequest.withOutput(voltage));
  }

  @Override
  public void setTelescopeVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    telescopeLeader.setControl(
        telescopeVoltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits));
  }

  @Override
  public void setWristVoltage(Voltage voltage) {
    wrist.setControl(wristVoltageRequest.withOutput(voltage));
  }

  @Override
  public void resetTelescopePosition(Distance extension) {
    telescopeLeader.setPosition(extension.in(Meters));
  }

  @Override
  public void stop() {
    pivotLeader.setControl(neutralRequest);
    telescopeLeader.setControl(neutralRequest);
    wrist.setControl(neutralRequest);
  }
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevatorIOSim.java`
```java
package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/** Simulated pivoting elevator: real TalonFX IO plus {@link PivotElevatorDynamics}. */
public class PivotElevatorIOSim extends PivotElevatorIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      TELESCOPE_GEAR_RATIO / TELESCOPE_DISTANCE_PER_ROTATION.in(Meters);

  private final PivotElevatorDynamics dynamics = new PivotElevatorDynamics();
  private double[] state = {
    SIM_STARTING_PIVOT.in(Radians), 0.0, SIM_STARTING_WRIST.in(Radians), 0.0, 0.0, 0.0
  };

  private final TalonFXSimState pivotSim = pivotLeader.getSimState();
  private final TalonFXSimState pivotFollowerSim = pivotFollower.getSimState();
  private final CANcoderSimState pivotEncoderSim = pivotEncoder.getSimState();
  private final TalonFXSimState telescopeSim = telescopeLeader.getSimState();
  private final TalonFXSimState telescopeFollowerSim = telescopeFollower.getSimState();
  private final TalonFXSimState wristSim = wrist.getSimState();
  private final CANcoderSimState wristEncoderSim = wristEncoder.getSimState();

  public PivotElevatorIOSim() {
    pivotSim.Orientation = orientation(PIVOT_INVERTED);
    telescopeSim.Orientation = orientation(TELESCOPE_INVERTED);
    wristSim.Orientation = orientation(WRIST_INVERTED);
    pivotEncoderSim.Orientation = orientation(PIVOT_CANCODER_CLOCKWISE_POSITIVE);
    wristEncoderSim.Orientation = orientation(WRIST_CANCODER_CLOCKWISE_POSITIVE);
    pivotSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    pivotFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    telescopeSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    telescopeFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    wristSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
  }

  private static ChassisReference orientation(boolean clockwisePositive) {
    return clockwisePositive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(PivotElevatorIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    pivotSim.setSupplyVoltage(battery);
    pivotFollowerSim.setSupplyVoltage(battery);
    pivotEncoderSim.setSupplyVoltage(battery);
    telescopeSim.setSupplyVoltage(battery);
    telescopeFollowerSim.setSupplyVoltage(battery);
    wristSim.setSupplyVoltage(battery);
    wristEncoderSim.setSupplyVoltage(battery);

    state =
        dynamics.simulate(
            state,
            pivotSim.getMotorVoltage(),
            telescopeSim.getMotorVoltage(),
            wristSim.getMotorVoltage(),
            Constants.LOOP_PERIOD.in(Seconds));

    double pivotRotations = Radians.of(state[0]).in(Rotations);
    double pivotRps = RadiansPerSecond.of(state[3]).in(RotationsPerSecond);
    double wristRotations = Radians.of(state[2]).in(Rotations);
    double wristRps = RadiansPerSecond.of(state[5]).in(RotationsPerSecond);

    pivotSim.setRawRotorPosition(pivotRotations * PIVOT_GEAR_RATIO);
    pivotSim.setRotorVelocity(pivotRps * PIVOT_GEAR_RATIO);
    pivotEncoderSim.setRawPosition(pivotRotations - PIVOT_CANCODER_OFFSET.in(Rotations));
    pivotEncoderSim.setVelocity(pivotRps);

    telescopeSim.setRawRotorPosition(state[1] * ROTOR_ROTATIONS_PER_METER);
    telescopeSim.setRotorVelocity(state[4] * ROTOR_ROTATIONS_PER_METER);

    wristSim.setRawRotorPosition(wristRotations * WRIST_GEAR_RATIO);
    wristSim.setRotorVelocity(wristRps * WRIST_GEAR_RATIO);
    wristEncoderSim.setRawPosition(wristRotations - WRIST_CANCODER_OFFSET.in(Rotations));
    wristEncoderSim.setVelocity(wristRps);

    super.updateInputs(inputs);
  }
}
```

File: `src/main/java/frc/robot/subsystems/pivotelevator/PivotElevator.java`
```java
package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.lib.StallDetector;
import frc.robot.lib.SysIdRoutine;
import frc.robot.lib.SysIdRoutine.Direction;
import frc.robot.subsystems.pivotelevator.PivotElevatorDynamics.JointVoltages;
import frc.robot.subsystems.pivotelevator.PivotElevatorKinematics.JointPose;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

/**
 * 2025 Reefscape-style pivoting elevator (pivot + telescope + wrist, 2910 2025 style) driven by
 * its own state machine.
 *
 * <ul>
 *   <li>{@code DISABLED} / {@code FAULT}: neutral.
 *   <li>{@code HOMING}: the telescope retracts into its hardstop until it stalls, then zeroes;
 *       pivot and wrist hold where they were.
 *   <li>{@code MOVING}: all joints move together (pivot change within {@code SWING_THRESHOLD}).
 *   <li>{@code RETRACTING} → {@code SWINGING} → {@code EXTENDING}: a big pivot swing first pulls the
 *       telescope in and tucks the wrist, then swings, then extends to the goal.
 *   <li>{@code AT_GOAL}: all three joints in tolerance.
 *   <li>{@code JAMMED}: a joint stalled or a sub-state timed out; neutral until a new goal.
 *   <li>{@code SYSID}: one joint runs a SysId test while the others hold.
 * </ul>
 *
 * <p>Extension is always clamped to the envelope (height and reach limits) at both the current and
 * the target pivot angle. Gravity feedforward for all joints comes from {@link
 * PivotElevatorDynamics} using the measured joint positions.
 */
public class PivotElevator implements Mechanism {
  /** Named poses. Cartesian goals give the wrist axis point and the end-effector angle. */
  public enum Goal {
    STOW(new JointPose(Degrees.of(85.0), Inches.of(0.0), Degrees.of(0.0))),
    CORAL_STATION(new JointPose(Degrees.of(60.0), Inches.of(2.0), Degrees.of(-30.0))),
    GROUND_INTAKE(new JointPose(Degrees.of(0.0), Inches.of(14.0), Degrees.of(-60.0))),
    L1(new JointPose(Degrees.of(30.0), Inches.of(0.0), Degrees.of(0.0))),
    L2(new JointPose(Degrees.of(85.0), Inches.of(4.0), Degrees.of(35.0))),
    L3(new JointPose(Degrees.of(85.0), Inches.of(18.0), Degrees.of(35.0))),
    L4(new JointPose(Degrees.of(88.0), Inches.of(40.0), Degrees.of(50.0))),
    LOWER_ALGAE(new JointPose(Degrees.of(80.0), Inches.of(12.0), Degrees.of(0.0))),
    UPPER_ALGAE(new JointPose(Degrees.of(82.0), Inches.of(26.0), Degrees.of(0.0))),
    /** Cartesian example: wrist axis 30 in forward, 2 in below the pivot, end effector at -10°. */
    PROCESSOR(new Translation2d(Inches.of(30.0), Inches.of(-2.0)), Degrees.of(-10.0)),
    BARGE(new JointPose(Degrees.of(95.0), Inches.of(48.0), Degrees.of(60.0))),
    /** Follows the point and angle from {@link #setTrackingSupplier}. */
    TRACKING();

    private final JointPose pose;
    private final Translation2d point;
    private final Angle endEffectorAngle;

    Goal(JointPose pose) {
      this.pose = pose;
      this.point = null;
      this.endEffectorAngle = null;
    }

    Goal(Translation2d point, Angle endEffectorAngle) {
      this.pose = null;
      this.point = point;
      this.endEffectorAngle = endEffectorAngle;
    }

    Goal() {
      this.pose = null;
      this.point = null;
      this.endEffectorAngle = null;
    }
  }

  public enum State {
    DISABLED,
    FAULT,
    HOMING,
    MOVING,
    RETRACTING,
    SWINGING,
    EXTENDING,
    AT_GOAL,
    JAMMED,
    SYSID
  }

  private enum Joint {
    PIVOT,
    TELESCOPE,
    WRIST
  }

  private final PivotElevatorIO io;
  private final PivotElevatorIOInputsAutoLogged inputs = new PivotElevatorIOInputsAutoLogged();
  private final PivotElevatorKinematics kinematics =
      new PivotElevatorKinematics(RETRACTED_LENGTH, MAX_EXTENSION, MAX_HEIGHT, MAX_REACH);
  private final PivotElevatorDynamics dynamics = new PivotElevatorDynamics();
  private final SysIdRoutine pivotSysId;
  private final SysIdRoutine telescopeSysId;
  private final SysIdRoutine wristSysId;

  private final Debouncer atGoalDebouncer = new Debouncer(AT_GOAL_DEBOUNCE.in(Seconds));
  private final StallDetector homingDetector = new StallDetector(HOMING_CURRENT, HOMING_DEBOUNCE);
  private final StallDetector pivotJamDetector = new StallDetector(PIVOT_JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector telescopeJamDetector =
      new StallDetector(TELESCOPE_JAM_CURRENT, JAM_DEBOUNCE);
  private final StallDetector wristJamDetector = new StallDetector(WRIST_JAM_CURRENT, JAM_DEBOUNCE);
  private final Timer stateTimer = new Timer();

  private final Alert disconnectedAlert =
      new Alert(
          "pivotelevator-disconnected",
          "Pivot elevator motor or CANcoder disconnected.",
          Alert.Level.HIGH);
  private final Alert jammedAlert =
      new Alert(
          "pivotelevator-jammed",
          "Pivot elevator jammed or failed to home. Set a new goal or rehome.",
          Alert.Level.HIGH);
  private final Alert unreachableAlert =
      new Alert(
          "pivotelevator-unreachable",
          "Pivot elevator goal is out of reach; holding last target.",
          Alert.Level.MEDIUM);

  private State state = State.DISABLED;
  private Goal goal = Goal.STOW;
  private Supplier<Translation2d> trackingPoint = () -> new Translation2d(Inches.of(30.0), Inches.of(0.0));
  private Supplier<Angle> trackingAngle = () -> Degrees.of(0.0);
  private JointPose lastTarget = Goal.STOW.pose;
  private JointPose heldTarget = null;
  private JointPose holdPose = Goal.STOW.pose;
  private boolean unreachable = false;

  private boolean homed = false;
  private boolean jammed = false;
  private boolean atGoal = false;
  private Joint sysIdJoint = null;
  private JointPose sysIdHold = Goal.STOW.pose;

  public PivotElevator(PivotElevatorIO io) {
    this.io = io;
    pivotSysId =
        new SysIdRoutine(
            "PivotElevator/Pivot",
            this,
            voltage -> runSysIdVoltage(Joint.PIVOT, voltage),
            this::endSysId,
            direction -> atSysIdLimit(Joint.PIVOT, direction),
            PIVOT_SYSID);
    telescopeSysId =
        new SysIdRoutine(
            "PivotElevator/Telescope",
            this,
            voltage -> runSysIdVoltage(Joint.TELESCOPE, voltage),
            this::endSysId,
            direction -> atSysIdLimit(Joint.TELESCOPE, direction),
            TELESCOPE_SYSID);
    wristSysId =
        new SysIdRoutine(
            "PivotElevator/Wrist",
            this,
            voltage -> runSysIdVoltage(Joint.WRIST, voltage),
            this::endSysId,
            direction -> atSysIdLimit(Joint.WRIST, direction),
            WRIST_SYSID);
    stateTimer.start();
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  // ---------------------------------------------------------------- public API

  /** Requests a goal. Also clears a jam so the mechanism retries. */
  public void setGoal(Goal newGoal) {
    if (newGoal != goal || heldTarget != null) {
      goal = newGoal;
      heldTarget = null;
      atGoal = false;
      atGoalDebouncer.calculate(false);
      stateTimer.restart();
    }
    jammed = false;
  }

  /** Wrist-axis point and end-effector angle followed while the goal is {@link Goal#TRACKING}. */
  public void setTrackingSupplier(Supplier<Translation2d> wristPoint, Supplier<Angle> endEffector) {
    trackingPoint = wristPoint;
    trackingAngle = endEffector;
  }

  public Goal getGoal() {
    return goal;
  }

  public State getState() {
    return state;
  }

  public boolean atGoal() {
    return atGoal;
  }

  public JointPose getPose() {
    return new JointPose(inputs.pivotPosition, inputs.telescopePosition, inputs.wristPosition);
  }

  public Translation2d getWristPoint() {
    return kinematics.wristPoint(getPose());
  }

  /** Envelope limit at the current pivot angle. */
  public Distance getMaxExtension() {
    return kinematics.maxExtension(inputs.pivotPosition);
  }

  public SysIdRoutine getPivotSysIdRoutine() {
    return pivotSysId;
  }

  public SysIdRoutine getTelescopeSysIdRoutine() {
    return telescopeSysId;
  }

  public SysIdRoutine getWristSysIdRoutine() {
    return wristSysId;
  }

  // ---------------------------------------------------------------- commands

  public Command goTo(Goal target) {
    return run(coroutine -> {
          setGoal(target);
          coroutine.waitUntil(this::atGoal);
        })
        .named("PivotElevator GoTo " + target);
  }

  public Command hold(Goal target) {
    Goal[] previous = new Goal[1];
    return run(coroutine -> {
          previous[0] = goal;
          setGoal(target);
          coroutine.park();
        })
        .whenExited(() -> setGoal(previous[0]))
        .named("PivotElevator Hold " + target);
  }

  /** Re-homes the telescope and finishes when homed. */
  public Command rehome() {
    return run(coroutine -> {
          homed = false;
          jammed = false;
          coroutine.waitUntil(() -> homed);
        })
        .named("PivotElevator Rehome");
  }

  /** Full SysId for the pivot, then the telescope, then the wrist. */
  public Command sysIdAll() {
    return Command.sequence(pivotSysId.all(), telescopeSysId.all(), wristSysId.all())
        .named("PivotElevator SysId All");
  }

  // ---------------------------------------------------------------- state machine

  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("PivotElevator", inputs);

    JointPose target = target();
    updateDetectors();
    State next = nextState(target);
    if (next != state) {
      if (next == State.HOMING || next == State.RETRACTING) {
        holdPose = getPose();
      }
      state = next;
      stateTimer.restart();
    }
    atGoal = state == State.AT_GOAL;
    applyOutput(target);

    disconnectedAlert.set(state == State.FAULT);
    jammedAlert.set(state == State.JAMMED);
    unreachableAlert.set(unreachable);
    Logger.recordOutput("PivotElevator/State", state);
    Logger.recordOutput("PivotElevator/Goal", goal);
    Logger.recordOutputMeasure("PivotElevator/TargetPivot", target.pivot());
    Logger.recordOutputMeasure("PivotElevator/TargetExtension", target.extension());
    Logger.recordOutputMeasure("PivotElevator/TargetWrist", target.wrist());
    Logger.recordOutputMeasure("PivotElevator/MaxExtension", getMaxExtension());
    Logger.recordOutput("PivotElevator/WristPoint", getWristPoint());
    Logger.recordOutput("PivotElevator/AtGoal", atGoal);
    Logger.recordOutput("PivotElevator/Homed", homed);
    Logger.recordOutput("PivotElevator/Unreachable", unreachable);
  }

  private void updateDetectors() {
    if (inputs.telescopeReset) {
      homed = false;
    }
    boolean telescopeSlow =
        inputs.telescopeVelocity.abs(MetersPerSecond)
            < TELESCOPE_STALL_VELOCITY.in(MetersPerSecond);

    if (state == State.HOMING) {
      if (homingDetector.update(inputs.telescopeStatorCurrent, telescopeSlow)) {
        io.resetTelescopePosition(Meters.zero());
        homed = true;
        homingDetector.reset();
      } else if (stateTimer.hasElapsed(HOMING_TIMEOUT)) {
        jammed = true;
      }
    } else {
      homingDetector.reset();
    }

    boolean moving =
        state == State.MOVING
            || state == State.RETRACTING
            || state == State.SWINGING
            || state == State.EXTENDING;
    if (moving) {
      boolean pivotStalled =
          pivotJamDetector.update(
              inputs.pivotStatorCurrent,
              inputs.pivotVelocity.abs(RadiansPerSecond) < PIVOT_STALL_VELOCITY.in(RadiansPerSecond));
      boolean telescopeStalled =
          telescopeJamDetector.update(inputs.telescopeStatorCurrent, telescopeSlow);
      boolean wristStalled =
          wristJamDetector.update(
              inputs.wristStatorCurrent,
              inputs.wristVelocity.abs(RadiansPerSecond) < WRIST_STALL_VELOCITY.in(RadiansPerSecond));
      boolean timedOut = goal != Goal.TRACKING && stateTimer.hasElapsed(MOVE_TIMEOUT);
      if (pivotStalled || telescopeStalled || wristStalled || timedOut) {
        jammed = true;
      }
    } else {
      pivotJamDetector.reset();
      telescopeJamDetector.reset();
      wristJamDetector.reset();
    }
  }

  private State nextState(JointPose target) {
    boolean connected =
        inputs.pivotLeaderConnected
            && inputs.pivotFollowerConnected
            && inputs.pivotEncoderConnected
            && inputs.telescopeLeaderConnected
            && inputs.telescopeFollowerConnected
            && inputs.wristConnected
            && inputs.wristEncoderConnected;
    if (!connected) {
      return State.FAULT;
    }
    if (RobotState.isDisabled()) {
      return State.DISABLED;
    }
    if (sysIdJoint != null) {
      return State.SYSID;
    }
    if (jammed) {
      return State.JAMMED;
    }
    if (!homed) {
      return State.HOMING;
    }

    double pivotError = Math.abs(target.pivot().in(Radians) - inputs.pivotPosition.in(Radians));
    switch (state) {
      case RETRACTING -> {
        boolean retracted =
            inputs.telescopePosition.in(Meters)
                <= safeExtension(target).in(Meters) + TELESCOPE_TOLERANCE.in(Meters);
        return retracted ? State.SWINGING : State.RETRACTING;
      }
      case SWINGING -> {
        return pivotError <= PIVOT_TOLERANCE.in(Radians) ? State.EXTENDING : State.SWINGING;
      }
      default -> {
        if (pivotError > SWING_THRESHOLD.in(Radians)) {
          return State.RETRACTING;
        }
      }
    }

    boolean inTolerance =
        inputs.pivotPosition.isNear(target.pivot(), PIVOT_TOLERANCE)
            && inputs.telescopePosition.isNear(commandedExtension(target), TELESCOPE_TOLERANCE)
            && inputs.wristPosition.isNear(target.wrist(), WRIST_TOLERANCE);
    State moving = state == State.EXTENDING ? State.EXTENDING : State.MOVING;
    return atGoalDebouncer.calculate(inTolerance) ? State.AT_GOAL : moving;
  }

  private void applyOutput(JointPose target) {
    JointVoltages ff =
        dynamics.gravityFeedforward(
            inputs.pivotPosition, inputs.telescopePosition, inputs.wristPosition);
    switch (state) {
      case DISABLED, FAULT, JAMMED -> io.stop();
      case HOMING -> {
        io.setPivotPosition(holdPose.pivot(), ff.pivot());
        io.setWristPosition(holdPose.wrist(), ff.wrist());
        io.setTelescopeVoltage(HOMING_VOLTAGE, true);
      }
      case RETRACTING -> {
        io.setPivotPosition(holdPose.pivot(), ff.pivot());
        io.setTelescopePosition(safeExtension(target), ff.telescope());
        io.setWristPosition(WRIST_TUCK, ff.wrist());
      }
      case SWINGING -> {
        io.setPivotPosition(target.pivot(), ff.pivot());
        io.setTelescopePosition(safeExtension(target), ff.telescope());
        io.setWristPosition(WRIST_TUCK, ff.wrist());
      }
      case MOVING, EXTENDING, AT_GOAL -> {
        io.setPivotPosition(target.pivot(), ff.pivot());
        io.setTelescopePosition(commandedExtension(target), ff.telescope());
        io.setWristPosition(target.wrist(), ff.wrist());
      }
      case SYSID -> {
        // The SysId command drives the joint under test; hold the others.
        if (sysIdJoint != Joint.PIVOT) {
          io.setPivotPosition(sysIdHold.pivot(), ff.pivot());
        }
        if (sysIdJoint != Joint.TELESCOPE) {
          io.setTelescopePosition(sysIdHold.extension(), ff.telescope());
        }
        if (sysIdJoint != Joint.WRIST) {
          io.setWristPosition(sysIdHold.wrist(), ff.wrist());
        }
      }
    }
  }

  /** Envelope limit at both the current and the target pivot angle. */
  private double envelope(JointPose target) {
    return Math.min(
        kinematics.maxExtension(inputs.pivotPosition).in(Meters),
        kinematics.maxExtension(target.pivot()).in(Meters));
  }

  private Distance commandedExtension(JointPose target) {
    return Meters.of(Math.min(target.extension().in(Meters), envelope(target)));
  }

  private Distance safeExtension(JointPose target) {
    return Meters.of(Math.min(SAFE_EXTENSION.in(Meters), envelope(target)));
  }

  /** Resolves the goal to clamped joints, keeping the last target if a point is unreachable. */
  private JointPose target() {
    Optional<JointPose> resolved;
    if (heldTarget != null) {
      resolved = Optional.of(heldTarget);
    } else if (goal.pose != null) {
      resolved = Optional.of(goal.pose);
    } else if (goal.point != null) {
      resolved = kinematics.inverse(goal.point, goal.endEffectorAngle);
    } else {
      resolved = kinematics.inverse(trackingPoint.get(), trackingAngle.get());
    }
    unreachable = resolved.isEmpty();
    resolved.ifPresent(pose -> lastTarget = clamp(pose));
    return lastTarget;
  }

  private static JointPose clamp(JointPose pose) {
    return new JointPose(
        Radians.of(
            Math.clamp(pose.pivot().in(Radians), PIVOT_MIN.in(Radians), PIVOT_MAX.in(Radians))),
        Meters.of(Math.clamp(pose.extension().in(Meters), 0.0, MAX_EXTENSION.in(Meters))),
        Radians.of(
            Math.clamp(pose.wrist().in(Radians), WRIST_MIN.in(Radians), WRIST_MAX.in(Radians))));
  }

  // ---------------------------------------------------------------- SysId hooks

  private void runSysIdVoltage(Joint joint, Voltage voltage) {
    if (sysIdJoint == null) {
      sysIdJoint = joint;
      sysIdHold = getPose();
    }
    switch (joint) {
      case PIVOT -> io.setPivotVoltage(voltage);
      case TELESCOPE -> io.setTelescopeVoltage(voltage, false);
      case WRIST -> io.setWristVoltage(voltage);
    }
  }

  private void endSysId() {
    sysIdJoint = null;
    heldTarget = getPose();
  }

  private boolean atSysIdLimit(Joint joint, Direction direction) {
    if (!homed) {
      return true;
    }
    boolean forward = direction == Direction.FORWARD;
    return switch (joint) {
      case PIVOT -> {
        double radians = inputs.pivotPosition.in(Radians);
        double margin = PIVOT_SYSID_MARGIN.in(Radians);
        yield forward
            ? radians >= PIVOT_MAX.in(Radians) - margin
            : radians <= PIVOT_MIN.in(Radians) + margin;
      }
      case TELESCOPE -> {
        double meters = inputs.telescopePosition.in(Meters);
        double margin = TELESCOPE_SYSID_MARGIN.in(Meters);
        yield forward ? meters >= getMaxExtension().in(Meters) - margin : meters <= margin;
      }
      case WRIST -> {
        double radians = inputs.wristPosition.in(Radians);
        double margin = WRIST_SYSID_MARGIN.in(Radians);
        yield forward
            ? radians >= WRIST_MAX.in(Radians) - margin
            : radians <= WRIST_MIN.in(Radians) + margin;
      }
    };
  }
}
```

- [ ] **Step 2: Build** — expected `BUILD SUCCESSFUL`.
- [ ] **Step 3: jshell spot check (not committed)** — kinematics round trip for every Cartesian/joint goal (inverse(forward(p)) == p), `maxExtension` at 0°, 45°, 88°, 95° against hand calculation, and every joint-pose goal's extension ≤ `maxExtension(pivot)` (so no goal is silently clamped).
- [ ] **Step 4: Commit** — message `Pivot Elevator`.

---
### Task 6: Superstructure, Robot wiring, OpModes, verification

**Files:**
- Modify (full replacement): `src/main/java/frc/robot/superstructure/Superstructure.java`, `src/main/java/frc/robot/Robot.java`, `src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java`
- Create: `src/main/java/frc/robot/opmodes/sysid/CtreSysIdOpMode.java` and 8 SysId OpModes (Step 2)

**Interfaces:**
- Consumes: everything above.
- Produces: `Superstructure(IntakeExtension, IntakeRollers, TurretShooter)`, `Superstructure.State {IDLING, INTAKING, SHOOTING, OUTTAKING}` (DesiredState unchanged), `isReadyToShoot()`; `Robot` public fields `drive, indexer, turretShooter, pivotElevator` added.

- [ ] **Step 1: Write the files**

File: `src/main/java/frc/robot/superstructure/Superstructure.java`
```java
package frc.robot.superstructure;

import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeRollers;
import frc.robot.turretshooter.TurretShooter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/**
 * 2026 REBUILT superstructure, same DesiredState → State pattern as 2064's 2026 code.
 *
 * <p>Shooting is delegated to the {@link TurretShooter}, which aims (including shoot-on-the-move),
 * spins up, and only feeds the indexer when everything is on target. Goals are set only when the
 * state changes.
 */
public class Superstructure implements Mechanism {
  public enum DesiredState {
    IDLE,
    INTAKE,
    SHOOT,
    OUTTAKE
  }

  public enum State {
    IDLING,
    INTAKING,
    SHOOTING,
    OUTTAKING
  }

  private final IntakeExtension extension;
  private final IntakeRollers rollers;
  private final TurretShooter turretShooter;

  private DesiredState desiredState = DesiredState.IDLE;
  private State state = null;

  public Superstructure(
      IntakeExtension extension, IntakeRollers rollers, TurretShooter turretShooter) {
    this.extension = extension;
    this.rollers = rollers;
    this.turretShooter = turretShooter;
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  public void setDesiredState(DesiredState desired) {
    desiredState = desired;
  }

  public DesiredState getDesiredState() {
    return desiredState;
  }

  public State getState() {
    return state;
  }

  public boolean isReadyToShoot() {
    return turretShooter.isReady();
  }

  /** Requests a state while the command runs, then returns to IDLE. */
  public Command request(DesiredState desired) {
    return run(coroutine -> {
          setDesiredState(desired);
          coroutine.park();
        })
        .whenExited(() -> setDesiredState(DesiredState.IDLE))
        .named("Superstructure " + desired);
  }

  private void periodic() {
    State next =
        switch (desiredState) {
          case IDLE -> State.IDLING;
          case INTAKE -> State.INTAKING;
          case SHOOT -> State.SHOOTING;
          case OUTTAKE -> State.OUTTAKING;
        };
    if (next != state) {
      enter(next);
      state = next;
    }

    Logger.recordOutput("Superstructure/DesiredState", desiredState);
    Logger.recordOutput("Superstructure/State", state);
    Logger.recordOutput("Superstructure/ReadyToShoot", isReadyToShoot());
  }

  /** Sets every mechanism's goal for a state. Runs once per transition. */
  private void enter(State next) {
    switch (next) {
      case IDLING -> {
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.IDLE);
        turretShooter.setRequest(TurretShooter.Request.IDLE);
      }
      case INTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        turretShooter.setRequest(TurretShooter.Request.IDLE);
      }
      case SHOOTING -> {
        // Keep the intake pulling fuel toward the indexer while shooting (2026 behaviour).
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        turretShooter.setRequest(TurretShooter.Request.SHOOT);
      }
      case OUTTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.EJECT);
        turretShooter.setRequest(TurretShooter.Request.IDLE);
      }
    }
  }
}
```

File: `src/main/java/frc/robot/Robot.java`
```java
package frc.robot;

import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.doublearm.DoubleArmIO;
import frc.robot.subsystems.doublearm.DoubleArmIOSim;
import frc.robot.subsystems.doublearm.DoubleArmIOTalonFX;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeExtensionIO;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOSim;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOTalonFX;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.indexer.IndexerIOSim;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.pivotelevator.PivotElevator;
import frc.robot.subsystems.pivotelevator.PivotElevatorIO;
import frc.robot.subsystems.pivotelevator.PivotElevatorIOSim;
import frc.robot.subsystems.pivotelevator.PivotElevatorIOTalonFX;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakePivotIO;
import frc.robot.subsystems.rotatingintake.IntakePivotIOSim;
import frc.robot.subsystems.rotatingintake.IntakePivotIOTalonFX;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.FlywheelIOTalonFX;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.HoodIO;
import frc.robot.subsystems.shooter.HoodIOSim;
import frc.robot.subsystems.shooter.HoodIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.superstructure.Superstructure;
import frc.robot.turretshooter.TurretShooter;
import frc.robot.turretshooter.TurretShooterConstants;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

/**
 * Robot entry point. Starts AdvantageKit logging, builds every mechanism with the IO for the
 * current mode, and runs the Commands v3 scheduler.
 *
 * <p>This snippet robot carries every example mechanism at once (unique CAN IDs per bus) so they
 * can all be exercised in simulation. A season robot copies only the packages it needs. OpModes in
 * {@code frc.robot.opmodes} (and subpackages) are discovered from their annotations and receive
 * this instance in their constructor.
 */
public class Robot extends LoggedOpModeRobot {
  public final Drive drive;
  public final Elevator elevator;
  public final Arm arm;
  public final DoubleArm doubleArm;
  public final IntakePivot intakePivot;
  public final frc.robot.subsystems.rotatingintake.IntakeRollers rotatingIntakeRollers;
  public final IntakeExtension intakeExtension;
  public final frc.robot.subsystems.extensionintake.IntakeRollers extensionIntakeRollers;
  public final Flywheel flywheel;
  public final Hood hood;
  public final Turret turret;
  public final Indexer indexer;
  public final TurretShooter turretShooter;
  public final PivotElevator pivotElevator;
  public final Superstructure superstructure;

  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    switch (Constants.CURRENT_MODE) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }
    Logger.start();

    var mode = Constants.CURRENT_MODE;
    // CTRE swerve is used in every mode; its state is logged as outputs (not replayed).
    drive = TunerConstants.createDrivetrain();
    elevator =
        new Elevator(
            switch (mode) {
              case REAL -> new ElevatorIOTalonFX();
              case SIM -> new ElevatorIOSim();
              case REPLAY -> new ElevatorIO() {};
            });
    arm =
        new Arm(
            switch (mode) {
              case REAL -> new ArmIOTalonFX();
              case SIM -> new ArmIOSim();
              case REPLAY -> new ArmIO() {};
            });
    doubleArm =
        new DoubleArm(
            switch (mode) {
              case REAL -> new DoubleArmIOTalonFX();
              case SIM -> new DoubleArmIOSim();
              case REPLAY -> new DoubleArmIO() {};
            });
    intakePivot =
        new IntakePivot(
            switch (mode) {
              case REAL -> new IntakePivotIOTalonFX();
              case SIM -> new IntakePivotIOSim();
              case REPLAY -> new IntakePivotIO() {};
            });
    rotatingIntakeRollers =
        new frc.robot.subsystems.rotatingintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.rotatingintake.IntakeRollersIO() {};
            });
    intakeExtension =
        new IntakeExtension(
            switch (mode) {
              case REAL -> new IntakeExtensionIOTalonFX();
              case SIM -> new IntakeExtensionIOSim();
              case REPLAY -> new IntakeExtensionIO() {};
            });
    extensionIntakeRollers =
        new frc.robot.subsystems.extensionintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.extensionintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.extensionintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.extensionintake.IntakeRollersIO() {};
            });
    flywheel =
        new Flywheel(
            switch (mode) {
              case REAL -> new FlywheelIOTalonFX();
              case SIM -> new FlywheelIOSim();
              case REPLAY -> new FlywheelIO() {};
            });
    hood =
        new Hood(
            switch (mode) {
              case REAL -> new HoodIOTalonFX();
              case SIM -> new HoodIOSim();
              case REPLAY -> new HoodIO() {};
            });
    turret =
        new Turret(
            switch (mode) {
              case REAL -> new TurretIOTalonFX();
              case SIM -> new TurretIOSim();
              case REPLAY -> new TurretIO() {};
            });
    indexer =
        new Indexer(
            switch (mode) {
              case REAL -> new IndexerIOTalonFX();
              case SIM -> new IndexerIOSim();
              case REPLAY -> new IndexerIO() {};
            });
    pivotElevator =
        new PivotElevator(
            switch (mode) {
              case REAL -> new PivotElevatorIOTalonFX();
              case SIM -> new PivotElevatorIOSim();
              case REPLAY -> new PivotElevatorIO() {};
            });

    turretShooter =
        new TurretShooter(
            turret,
            flywheel,
            hood,
            indexer,
            drive::getPose,
            drive::getFieldVelocity,
            () -> AllianceFlip.apply(TurretShooterConstants.BLUE_HUB));
    superstructure = new Superstructure(intakeExtension, extensionIntakeRollers, turretShooter);
  }

  @Override
  public void robotPeriodic() {
    // Runs mechanism periodic callbacks, polls triggers, and resumes command coroutines.
    Scheduler.getDefault().run();
  }
}
```

File: `src/main/java/frc/robot/opmodes/DefaultTeleopOpMode.java`
```java
package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.pivotelevator.PivotElevator;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakeRollers;
import frc.robot.superstructure.Superstructure.DesiredState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Example teleop bindings for every snippet. Bindings only request goals; the mechanisms' state
 * machines do the rest.
 *
 * <ul>
 *   <li>Driver (port 0): field-centric swerve on the sticks, X-lock on left stick press; 2026
 *       superstructure — right trigger intake, right bumper shoot (shoot-on-the-move), left bumper
 *       outtake (all while held).
 *   <li>Operator (port 1): 2025 elevator on A/B/X/Y (L1–L4) and the D-pad (barge, stow, algae);
 *       2024 arm on the bumpers (hold amp / subwoofer); 2024 ground intake on the right trigger;
 *       2023 double arm on the left trigger (hold high cone).
 *   <li>Pivoting elevator (port 2): A/B/X/Y L1–L4; D-pad barge / stow / lower algae / upper algae;
 *       left bumper coral station; right bumper ground intake; view processor.
 * </ul>
 */
@Teleop(name = "Default Teleop", group = "Competition")
public class DefaultTeleopOpMode extends PeriodicOpMode {
  private final CommandXboxController driver = new CommandXboxController(0);
  private final CommandXboxController operator = new CommandXboxController(1);
  private final CommandXboxController pivotOperator = new CommandXboxController(2);
  private final Command teleopDrive;

  public DefaultTeleopOpMode(Robot robot) {
    teleopDrive =
        robot.drive.fieldCentric(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX());
    driver.leftStick().whileTrue(robot.drive.brake());

    driver.rightTrigger().whileTrue(robot.superstructure.request(DesiredState.INTAKE));
    driver.rightBumper().whileTrue(robot.superstructure.request(DesiredState.SHOOT));
    driver.leftBumper().whileTrue(robot.superstructure.request(DesiredState.OUTTAKE));

    operator.a().onTrue(robot.elevator.goTo(Elevator.Goal.L1));
    operator.b().onTrue(robot.elevator.goTo(Elevator.Goal.L2));
    operator.x().onTrue(robot.elevator.goTo(Elevator.Goal.L3));
    operator.y().onTrue(robot.elevator.goTo(Elevator.Goal.L4));
    operator.dpadUp().onTrue(robot.elevator.goTo(Elevator.Goal.BARGE));
    operator.dpadDown().onTrue(robot.elevator.goTo(Elevator.Goal.STOW));
    operator.dpadLeft().onTrue(robot.elevator.goTo(Elevator.Goal.LOWER_ALGAE));
    operator.dpadRight().onTrue(robot.elevator.goTo(Elevator.Goal.UPPER_ALGAE));

    operator.leftBumper().whileTrue(robot.arm.hold(Arm.Goal.AMP));
    operator.rightBumper().whileTrue(robot.arm.hold(Arm.Goal.SUBWOOFER));

    operator
        .rightTrigger()
        .whileTrue(
            Command.parallel(
                    robot.intakePivot.hold(IntakePivot.Goal.DEPLOYED),
                    robot.rotatingIntakeRollers.hold(IntakeRollers.Goal.INTAKE))
                .named("Ground Intake"));

    operator.leftTrigger().whileTrue(robot.doubleArm.hold(DoubleArm.Goal.HIGH_CONE));

    pivotOperator.a().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L1));
    pivotOperator.b().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L2));
    pivotOperator.x().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L3));
    pivotOperator.y().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.L4));
    pivotOperator.dpadUp().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.BARGE));
    pivotOperator.dpadDown().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.STOW));
    pivotOperator.dpadLeft().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.LOWER_ALGAE));
    pivotOperator.dpadRight().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.UPPER_ALGAE));
    pivotOperator.leftBumper().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.CORAL_STATION));
    pivotOperator.rightBumper().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.GROUND_INTAKE));
    pivotOperator.view().onTrue(robot.pivotElevator.goTo(PivotElevator.Goal.PROCESSOR));
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(teleopDrive);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(teleopDrive);
  }
}
```

File: `src/main/java/frc/robot/opmodes/sysid/CtreSysIdOpMode.java`
```java
package frc.robot.opmodes.sysid;

import com.ctre.phoenix6.SignalLogger;
import frc.robot.lib.SysIdRoutine;

/**
 * SysId OpMode for CTRE swerve routines: also starts CTRE's SignalLogger so the motor data needed by
 * the SysId tool is captured in a hoot log (convert it to wpilog in Tuner X).
 */
public abstract class CtreSysIdOpMode extends SysIdOpMode {
  protected CtreSysIdOpMode(SysIdRoutine routine) {
    super(routine);
  }

  @Override
  public void start() {
    SignalLogger.start();
  }

  @Override
  public void end() {
    SignalLogger.stop();
  }
}
```

- [ ] **Step 2: Generate the SysId OpModes**

```bash
cd /home/levi/repos/robotics/Subsystem-Snippets/src/main/java/frc/robot/opmodes/sysid
while IFS='|' read -r cls base name routine; do
cat > "$cls.java" <<EOF
package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for $name. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: $name", group = "SysId")
public class $cls extends $base {
  public $cls(Robot robot) {
    super($routine);
  }
}
EOF
done <<'TABLE'
DriveTranslationSysIdOpMode|CtreSysIdOpMode|Drive Translation|robot.drive.getTranslationSysIdRoutine()
DriveSteerSysIdOpMode|CtreSysIdOpMode|Drive Steer|robot.drive.getSteerSysIdRoutine()
DriveRotationSysIdOpMode|CtreSysIdOpMode|Drive Rotation|robot.drive.getRotationSysIdRoutine()
SpindexerSysIdOpMode|SysIdOpMode|Indexer Spindexer|robot.indexer.getSpindexerSysIdRoutine()
KickerSysIdOpMode|SysIdOpMode|Indexer Kicker|robot.indexer.getKickerSysIdRoutine()
PivotElevatorPivotSysIdOpMode|SysIdOpMode|Pivot Elevator Pivot|robot.pivotElevator.getPivotSysIdRoutine()
PivotElevatorTelescopeSysIdOpMode|SysIdOpMode|Pivot Elevator Telescope|robot.pivotElevator.getTelescopeSysIdRoutine()
PivotElevatorWristSysIdOpMode|SysIdOpMode|Pivot Elevator Wrist|robot.pivotElevator.getWristSysIdRoutine()
TABLE
ls | wc -l
```

Expected: 21 files (12 from Phase 1 + `CtreSysIdOpMode` + 8 new).

- [ ] **Step 3: Build** — expected `BUILD SUCCESSFUL`.
- [ ] **Step 4: Commit** — message `Superstructure`.

- [ ] **Step 5: Enabled sim verification (temporary patch, never committed)**

Append to `Robot` (before the final `}`):

```java
  private int simLoops = 0;
  private PivotElevator.State lastPivotState = null;
  private double worstEnvelopeExcess = Double.NEGATIVE_INFINITY;
  private double circleRadius = 3.0;

  @Override
  public void simulationPeriodic() {
    simLoops++;
    var hub = TurretShooterConstants.BLUE_HUB;
    if (simLoops == 50) {
      drive.resetPose(
          new org.wpilib.math.geometry.Pose2d(
              hub.plus(new org.wpilib.math.geometry.Translation2d(3.0, 0.0)),
              org.wpilib.math.geometry.Rotation2d.ZERO));
      org.wpilib.simulation.DriverStationSim.setRobotMode(
          org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
      org.wpilib.simulation.DriverStationSim.setEnabled(true);
      org.wpilib.simulation.DriverStationSim.notifyNewData();
    }
    if (simLoops == 60) {
      var circle = new com.ctre.phoenix6.swerve.SwerveRequest.FieldCentric();
      Scheduler.getDefault()
          .schedule(
              drive.drive(
                  () -> {
                    var offset = drive.getPose().getTranslation().minus(hub);
                    double r = offset.getNorm();
                    double radial = 1.5 * (circleRadius - r);
                    double tx = -offset.getY() / r;
                    double ty = offset.getX() / r;
                    return circle
                        .withVelocityX(2.0 * tx + radial * offset.getX() / r)
                        .withVelocityY(2.0 * ty + radial * offset.getY() / r);
                  }));
      superstructure.setDesiredState(Superstructure.DesiredState.SHOOT);
      pivotElevator.setGoal(PivotElevator.Goal.L4);
    }
    if (simLoops == 700) {
      circleRadius = 9.0; // beyond the shot map: expect NO_SHOT
      pivotElevator.setGoal(PivotElevator.Goal.GROUND_INTAKE);
    }
    if (pivotElevator.getState() != lastPivotState) {
      lastPivotState = pivotElevator.getState();
      System.out.printf("[PIVOT %d] %s%n", simLoops, lastPivotState);
    }
    if (simLoops > 100) {
      worstEnvelopeExcess =
          Math.max(
              worstEnvelopeExcess,
              pivotElevator.getPose().extension().in(org.wpilib.units.Units.Inches)
                  - pivotElevator.getMaxExtension().in(org.wpilib.units.Units.Inches));
    }
    if (simLoops % 100 == 0 && simLoops <= 1200) {
      var sol = turretShooter.getSolution();
      System.out.printf(
          "[AIM %d] shooter=%s valid=%s dist=%.2fm turret=%s/%.1fdeg target=%.1fdeg flywheel=%s hood=%s indexer=%s speed=%.2fm/s envelopeExcess=%.2fin%n",
          simLoops,
          turretShooter.getState(),
          sol.valid(),
          sol.distance().in(org.wpilib.units.Units.Meters),
          turret.getState(),
          turret.getAngle().in(org.wpilib.units.Units.Degrees),
          sol.turretAngle().getDegrees(),
          flywheel.getState(),
          hood.getState(),
          indexer.getState(),
          Math.hypot(drive.getFieldVelocity().vx, drive.getFieldVelocity().vy),
          worstEnvelopeExcess);
    }
  }
```

Run `timeout 90 ./gradlew run --console=plain` and grep `AIM|PIVOT|Exception`. Expected:
- `[AIM 300..600]`: speed ≈ 2 m/s, `valid=true`, distance ≈ 3 m, turret tracking (`AT_GOAL`/`MOVING` alternating is acceptable while moving), shooter reaches `FEEDING` at least once and indexer `FEEDING`.
- `[AIM 900+]`: distance > 5.5 m → `NO_SHOT`, indexer `IDLE`/`CLEARING`.
- `[PIVOT]`: `HOMING` → `RETRACTING`/`SWINGING`/`EXTENDING` or `MOVING` → `AT_GOAL` for L4, then after loop 700 `RETRACTING → SWINGING → EXTENDING → AT_GOAL` for GROUND_INTAKE.
- `envelopeExcess` ≤ 0.5 in (tolerance) throughout.

Anything else (FAULT, JAMMED, no FEEDING, sequence skipped) is a bug: use superpowers:systematic-debugging, fix in the owning task's files, update this plan's code to match, rebuild. Then revert the patch with `git checkout src/main/java/frc/robot/Robot.java` and commit any fix with the owning subsystem's name.

---

## Self-review notes

- Spec coverage: Drive (Task 2), Indexer (3), AimSolver/ShotMap ToF/Turret reachability/TurretShooter (4), PivotElevator kinematics/dynamics/envelope/sequencing/SysId/sim (5), Superstructure/Robot/OpModes/SysId OpModes/verification (6), AllianceFlip + field (1).
- Placeholder scan: shot-map times of flight and all new masses/gains are intentionally placeholder values, marked in their constants files.
- Type consistency: `AimSolution.yawRate()` feeds `Turret.setTrackingSupplier(..., Supplier<AngularVelocity>)`; `TurretShooter.Request`/`State`, `Indexer.Goal`, `PivotElevator.Goal`/`State` names match their uses in Tasks 4–6.
