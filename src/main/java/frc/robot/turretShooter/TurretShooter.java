package frc.robot.turretShooter;

import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Shots.SHOT_MAP;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Geometry.MAX_ANGLE;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Geometry.MIN_ANGLE;
import static frc.robot.turretShooter.TurretShooterConstants.Aiming.*;
import static frc.robot.turretShooter.TurretShooterConstants.Mount.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import frc.robot.subsystems.indexerSubsystem.Indexer;
import frc.robot.subsystems.shooterSubsystem.Flywheel;
import frc.robot.subsystems.shooterSubsystem.Hood;
import frc.robot.subsystems.turretSubsystem.Turret;
import frc.robot.turretShooter.AimSolver.AimSolution;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * If the hood and turret are lined up but the flywheel is still spinning up, we need to wait. We
 * give all three the same shot and decide when to run the indexer here.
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
                    SHOT_MAP,
                    TURRET_OFFSET,
                    TURRET_ZERO,
                    LATENCY,
                    ITERATIONS,
                    CONVERGENCE_TOLERANCE,
                    MIN_LEAD_SPEED);

    private AimSolution solution = AimSolution.none();
    private long solutionTimestamp = Long.MIN_VALUE;

    @AutoLogOutput(key = "TurretShooter/Request")
    private Request request = Request.IDLE;

    @AutoLogOutput(key = "TurretShooter/State")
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

        // Suppliers call currentSolution() so mechanisms whose periodic runs earlier still get this
        // loop's solution (computed once per AdvantageKit timestamp).
        turret.setTrackingSupplier(
                () -> currentSolution().turretAngle(), () -> currentSolution().turretVelocity());
        flywheel.setTrackingSupplier(() -> currentSolution().flywheelSpeed());
        hood.setTrackingSupplier(() -> currentSolution().hoodAngle());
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

    // BINDINGS

    /** Let go to stop feeding and spin down the flywheel. */
    public void bindWhileHeld(Trigger button, Request desired) {
        button.whileTrue(request(desired));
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

    // AIMING

    private AimSolution currentSolution() {
        long now = Logger.getTimestamp();
        if (now != solutionTimestamp) {
            solutionTimestamp = now;
            solution = aimSolver.solve(robotPose.get(), fieldVelocity.get(), target.get());
        }
        return solution;
    }

    private void periodic() {
        var current = currentSolution();

        var next = nextState(current);
        if (next != state) {
            enter(next);
            state = next;
        }

        updateTelemetry(current);
    }

    /** Draw the actual barrel direction and the point we're trying to hit separately. */
    private void updateTelemetry(AimSolution current) {
        var pose = robotPose.get();
        var fieldTargetHeading = pose.getRotation().plus(TURRET_ZERO).plus(current.turretAngle());
        var actualTurretYaw =
                pose.getRotation().plus(TURRET_ZERO).plus(new Rotation2d(turret.getAngle()));
        var hoodElevationRad = hood.getAngle().in(Radians);
        var turretFieldXy = pose.getTranslation().plus(TURRET_OFFSET.rotateBy(pose.getRotation()));
        var turretOrigin =
                new Translation3d(
                        turretFieldXy.getX(), turretFieldXy.getY(), TURRET_HEIGHT.in(Meters));
        var stickLength = AIM_STICK_LENGTH.in(Meters);
        var aimTip =
                turretOrigin.plus(
                        new Translation3d(
                                stickLength * Math.cos(hoodElevationRad) * actualTurretYaw.getCos(),
                                stickLength * Math.cos(hoodElevationRad) * actualTurretYaw.getSin(),
                                stickLength * Math.sin(hoodElevationRad)));
        var turretPose3d =
                new Pose3d(
                        turretOrigin,
                        new Rotation3d(0.0, -hoodElevationRad, actualTurretYaw.getRadians()));
        var virtualTarget3d =
                new Translation3d(
                        current.virtualTarget().getX(),
                        current.virtualTarget().getY(),
                        TURRET_HEIGHT.in(Meters));

        Logger.recordOutput("TurretShooter/SolutionValid", current.valid());
        Logger.recordOutputMeasure("TurretShooter/Distance", current.distance());
        Logger.recordOutput(
                "TurretShooter/VirtualTarget",
                new Pose2d(current.virtualTarget(), fieldTargetHeading));
        Logger.recordOutput("TurretShooter/TurretPose", turretPose3d);
        Logger.recordOutput("TurretShooter/AimLine", new Translation3d[] {turretOrigin, aimTip});
        Logger.recordOutput(
                "TurretShooter/TargetLine", new Translation3d[] {turretOrigin, virtualTarget3d});
    }

    // STATE MACHINE

    private State nextState(AimSolution current) {
        if (request == Request.IDLE) {
            return State.IDLE;
        }
        var turretState = turret.getState();
        var turretHealthy =
                turretState == Turret.State.MOVING || turretState == Turret.State.AT_GOAL;
        var reachable =
                Turret.wrap(current.turretAngle(), turret.getAngle(), MIN_ANGLE, MAX_ANGLE)
                        .reachable();
        if (!current.valid() || !reachable || !turretHealthy) {
            return State.NO_SHOT;
        }
        var aimError =
                Math.abs(
                        new Rotation2d(turret.getAngle())
                                .minus(current.turretAngle())
                                .getDegrees());
        var aimed = aimError <= AIM_TOLERANCE.in(Degrees) && hood.atGoal();
        // A ball slows the flywheel down as it leaves. Keep feeding during that brief dip
        // as long as we are still aimed at the target.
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
