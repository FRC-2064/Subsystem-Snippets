package frc.robot.subsystems.driveSubsystem;

import static frc.robot.subsystems.driveSubsystem.DriveConstants.Control.*;
import static frc.robot.subsystems.driveSubsystem.DriveConstants.Simulation.*;
import static frc.robot.subsystems.driveSubsystem.DriveConstants.SysId.*;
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
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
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
 * CTRE updates the pose faster than our robot loop runs. We take a snapshot each loop so we can see
 * the pose and module speeds together in AdvantageScope.
 */
public class Drive extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Mechanism {
    // REQUESTS AND SYSID

    private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();
    private final SwerveRequest.SwerveDriveBrake brakeRequest =
            new SwerveRequest.SwerveDriveBrake();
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

    // STATE

    private boolean appliedOperatorPerspective = false;
    private Notifier simNotifier = null;
    private double lastSimTime = 0.0;
    private double poseResetTime = Double.NEGATIVE_INFINITY;
    private double lastPoseTime = Timer.getTimestamp();
    private Pose2d simPose = new Pose2d();

    @AutoLogOutput(key = "Drive/Pose")
    private Pose2d pose = new Pose2d();

    @AutoLogOutput(key = "Drive/Velocity")
    private ChassisVelocities velocity = new ChassisVelocities();

    @AutoLogOutput(key = "Drive/OdometryFrequency")
    private double odometryFrequency = 0.0;

    @AutoLogOutput(key = "Drive/FailedDaqs")
    private int failedDaqs = 0;

    // CONSTRUCTION

    /** Builds the drivetrain from {@link TunerConstants}. Call once at startup. */
    public static Drive create() {
        return TunerConstants.createDrivetrain();
    }

    public Drive(
            SwerveDrivetrainConstants drivetrainConstants,
            SwerveModuleConstants<?, ?, ?>... modules) {
        super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);

        translationSysId =
                new SysIdRoutine(
                        "Drive/Translation",
                        this,
                        volts -> setControl(translationRequest.withVolts(volts)),
                        this::stop,
                        direction -> false,
                        TRANSLATION_SYSID,
                        state -> SignalLogger.writeString("SysIdTranslation_State", state));
        steerSysId =
                new SysIdRoutine(
                        "Drive/Steer",
                        this,
                        volts -> setControl(steerRequest.withVolts(volts)),
                        this::stop,
                        direction -> false,
                        STEER_SYSID,
                        state -> SignalLogger.writeString("SysIdSteer_State", state));
        rotationSysId =
                new SysIdRoutine(
                        "Drive/Rotation",
                        this,
                        volts -> {
                            // CTRE's rotation SysId uses the voltage channel to command rad/s.
                            setControl(rotationRequest.withRotationalRate(volts.in(Volts)));
                            SignalLogger.writeDouble("Rotational_Rate", volts.in(Volts));
                        },
                        this::stop,
                        direction -> false,
                        ROTATION_SYSID,
                        state -> SignalLogger.writeString("SysIdRotation_State", state));

        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            startSimThread();
        }
        setDefaultCommand(idleCommand());
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    // BINDINGS

    /** Hold to turn the wheels into an X so the robot resists being pushed. */
    public void bindBrake(Trigger button) {
        button.whileTrue(brake());
    }

    // COMMANDS

    /** Clear the last swerve request even if an auto is still waiting on another mechanism. */
    public void stop() {
        setControl(idleRequest);
    }

    /** Sends an idle request every loop. Runs by default when no drive command is active. */
    public Command idleCommand() {
        return runRepeatedly(this::stop).named("Drive Idle");
    }

    /** Sends whatever swerve request the supplier returns every loop until canceled. */
    public Command drive(Supplier<SwerveRequest> request) {
        return runRepeatedly(() -> setControl(request.get())).named("Drive");
    }

    /**
     * Field-centric teleop driving from joystick fractions (-1 to 1) in the driver's perspective.
     * Forward is away from the alliance wall and left is to the driver's left.
     */
    public Command fieldCentric(
            DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
        var speed = MAX_SPEED.in(MetersPerSecond);
        var turnRate = MAX_ANGULAR_RATE.in(RadiansPerSecond);
        return runRepeatedly(
                        () -> {
                            var x = forward.getAsDouble() * speed;
                            var y = left.getAsDouble() * speed;
                            var omega = counterClockwise.getAsDouble() * turnRate;
                            setControl(
                                    fieldCentricRequest
                                            .withVelocityX(x)
                                            .withVelocityY(y)
                                            .withRotationalRate(omega));
                        })
                .named("Drive Field Centric");
    }

    /** Turns the wheels into an X while the command runs. Release to return to normal driving. */
    public Command brake() {
        return runRepeatedly(() -> setControl(brakeRequest)).named("Drive Brake");
    }

    // POSE AND VISION

    public Pose2d getPose() {
        return getState().Pose;
    }

    /** Robot velocity in the field frame (m/s and rad/s). */
    public ChassisVelocities getFieldVelocity() {
        var state = getState();
        return state.Velocity.toFieldRelative(state.Pose.getRotation());
    }

    public AngularVelocity getYawRate() {
        return RadiansPerSecond.of(getState().Velocity.omega);
    }

    /** Give the simulated cameras a pose that doesn't include their own measurement noise. */
    public Pose2d getSimPose() {
        return simPose;
    }

    @Override
    public void resetPose(Pose2d start) {
        super.resetPose(start);
        poseResetTime = Timer.getTimestamp();
        simPose = start;
        lastPoseTime = poseResetTime;
    }

    /**
     * Feeds a vision pose using a WPILib timestamp (from PhotonVision or Limelight). We shift the
     * timestamp into CTRE's clock so the pose estimator lines it up with the right odometry sample.
     */
    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        // A frame taken before we reset odometry belongs to the old starting pose.
        if (timestampSeconds < poseResetTime) {
            return;
        }
        super.addVisionMeasurement(visionRobotPoseMeters, toCtreTime(timestampSeconds));
    }

    /**
     * Feeds a vision pose with custom standard deviations using a WPILib timestamp, shifted into
     * CTRE's clock epoch.
     */
    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double timestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {
        // A frame taken before we reset odometry belongs to the old starting pose.
        if (timestampSeconds < poseResetTime) {
            return;
        }
        super.addVisionMeasurement(
                visionRobotPoseMeters, toCtreTime(timestampSeconds), visionMeasurementStdDevs);
    }

    /** Looks up where odometry thinks the robot was at a WPILib timestamp. */
    @Override
    public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
        return super.samplePoseAt(toCtreTime(timestampSeconds));
    }

    private static double toCtreTime(double wpilibTimestampSeconds) {
        return (Utils.getCurrentTimeSeconds() - Timer.getTimestamp()) + wpilibTimestampSeconds;
    }

    // SYSID

    public SysIdRoutine getTranslationSysIdRoutine() {
        return translationSysId;
    }

    public SysIdRoutine getSteerSysIdRoutine() {
        return steerSysId;
    }

    public SysIdRoutine getRotationSysIdRoutine() {
        return rotationSysId;
    }

    // PERIODIC AND SIMULATION

    private void periodic() {
        // Set driver perspective once, then only update while disabled so controls never flip
        // mid-match, while a mid-match reboot still picks up the right alliance side.
        if (!appliedOperatorPerspective || RobotState.isDisabled()) {
            MatchState.getAlliance()
                    .ifPresent(
                            alliance -> {
                                setOperatorForwardDirection(
                                        alliance == Alliance.RED
                                                ? RED_PERSPECTIVE
                                                : BLUE_PERSPECTIVE);
                                appliedOperatorPerspective = true;
                            });
        }

        var state = getStateCopy();
        if (state.Pose != null) {
            pose = state.Pose;
        }
        if (state.Velocity != null) {
            velocity = state.Velocity;
        }
        if (Constants.CURRENT_MODE == Constants.Mode.SIM) {
            var now = Timer.getTimestamp();
            simPose = simPose.plus(velocity.toTwist2d(now - lastPoseTime).exp());
            lastPoseTime = now;
            Logger.recordOutput("Drive/SimPose", simPose);
        }
        odometryFrequency = state.OdometryPeriod > 0.0 ? 1.0 / state.OdometryPeriod : 0.0;
        failedDaqs = state.FailedDaqs;

        Logger.recordOutput("Drive/ModuleVelocities", state.ModuleVelocities);
        Logger.recordOutput("Drive/ModuleTargets", state.ModuleTargets);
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
                            var now = Utils.getCurrentTimeSeconds();
                            var dt = Math.min(Math.max(now - lastSimTime, 1e-6), 0.05);
                            lastSimTime = now;
                            updateSimState(dt, RobotController.getBatteryVoltage());
                        });
        simNotifier.startPeriodic(SIM_LOOP_PERIOD);
    }
}
