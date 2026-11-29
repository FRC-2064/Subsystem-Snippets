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
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import java.util.Optional;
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
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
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

    if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
      startSimThread();
    }
    setDefaultCommand(idleCommand());
    getRegisteredScheduler().addPeriodic(this::periodic);
  }

  /** Applies the idle swerve request every loop (used as the default outside teleop). */
  public Command idleCommand() {
    return runRepeatedly(() -> setControl(idleRequest)).named("Drive Idle");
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
                            counterClockwise.getAsDouble()
                                * MAX_ANGULAR_RATE.in(RadiansPerSecond))))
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

  /**
   * Adds a vision measurement using a WPILib {@link Timer#getTimestamp()} timestamp (from
   * PhotonVision or Limelight), converting it to CTRE's {@link Utils#getCurrentTimeSeconds()} clock
   * epoch.
   */
  @Override
  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    super.addVisionMeasurement(visionRobotPoseMeters, toCtreTime(timestampSeconds));
  }

  /**
   * Adds a vision measurement with per-measurement standard deviations using a WPILib timestamp,
   * converting it to CTRE's {@link Utils#getCurrentTimeSeconds()} clock epoch.
   */
  @Override
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    super.addVisionMeasurement(
        visionRobotPoseMeters, toCtreTime(timestampSeconds), visionMeasurementStdDevs);
  }

  /** Samples the odometry pose history at a WPILib timestamp. */
  @Override
  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return super.samplePoseAt(toCtreTime(timestampSeconds));
  }

  private static double toCtreTime(double wpilibTimestampSeconds) {
    return (Utils.getCurrentTimeSeconds() - Timer.getTimestamp()) + wpilibTimestampSeconds;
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
    Logger.recordOutput(
        "Drive/OdometryFrequency", state.OdometryPeriod > 0.0 ? 1.0 / state.OdometryPeriod : 0.0);
    Logger.recordOutput("Drive/FailedDaqs", state.FailedDaqs);
  }

  @Override
  public void close() {
    if (simNotifier != null) {
      simNotifier.close();
      simNotifier = null;
    }
    super.close();
  }

  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double now = Utils.getCurrentTimeSeconds();
              double dt = Math.min(Math.max(now - lastSimTime, 1e-6), 0.05);
              lastSimTime = now;
              updateSimState(dt, RobotController.getBatteryVoltage());
            });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }
}
