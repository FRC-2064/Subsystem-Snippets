package frc.robot.turretshooter;

import static frc.robot.turretshooter.TurretShooterConstants.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretConstants;
import frc.robot.turretshooter.AimSolver.AimSolution;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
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
 *   <li>{@code READY}: turret within {@code AIM_TOLERANCE} of the solution, hood at goal, flywheel
 *       at speed (request {@code AIM}).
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
  private long solutionTimestamp = Long.MIN_VALUE;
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

  /** Holds a request while the command runs, then returns to IDLE. */
  public Command request(Request desired) {
    return run(coroutine -> {
          setRequest(desired);
          coroutine.park();
        })
        .whenExited(() -> setRequest(Request.IDLE))
        .named("TurretShooter " + desired);
  }

  private AimSolution currentSolution() {
    long now = Logger.getTimestamp();
    if (now != solutionTimestamp) {
      solutionTimestamp = now;
      solution = aimSolver.solve(robotPose.get(), fieldVelocity.get(), target.get());
    }
    return solution;
  }

  private void periodic() {
    AimSolution current = currentSolution();

    State next = nextState(current);
    if (next != state) {
      enter(next);
      state = next;
    }

    Pose2d pose = robotPose.get();
    Rotation2d fieldTargetHeading =
        pose.getRotation().plus(TURRET_ZERO).plus(current.turretAngle());
    Rotation2d actualTurretYaw =
        pose.getRotation().plus(TURRET_ZERO).plus(new Rotation2d(turret.getAngle()));
    double hoodElevationRad = hood.getAngle().in(Radians);
    Translation2d turretFieldXy =
        pose.getTranslation().plus(TURRET_OFFSET.rotateBy(pose.getRotation()));
    Translation3d turretOrigin =
        new Translation3d(turretFieldXy.getX(), turretFieldXy.getY(), TURRET_HEIGHT.in(Meters));
    double stickLength = AIM_STICK_LENGTH.in(Meters);
    Translation3d aimTip =
        turretOrigin.plus(
            new Translation3d(
                stickLength * Math.cos(hoodElevationRad) * actualTurretYaw.getCos(),
                stickLength * Math.cos(hoodElevationRad) * actualTurretYaw.getSin(),
                stickLength * Math.sin(hoodElevationRad)));
    Pose3d turretPose3d =
        new Pose3d(
            turretOrigin, new Rotation3d(0.0, -hoodElevationRad, actualTurretYaw.getRadians()));
    Translation3d virtualTarget3d =
        new Translation3d(
            current.virtualTarget().getX(),
            current.virtualTarget().getY(),
            TURRET_HEIGHT.in(Meters));

    Logger.recordOutput("TurretShooter/State", state);
    Logger.recordOutput("TurretShooter/Request", request);
    Logger.recordOutput("TurretShooter/SolutionValid", current.valid());
    Logger.recordOutputMeasure("TurretShooter/Distance", current.distance());
    Logger.recordOutput(
        "TurretShooter/VirtualTarget", new Pose2d(current.virtualTarget(), fieldTargetHeading));
    Logger.recordOutput("TurretShooter/TurretPose", turretPose3d);
    Logger.recordOutput("TurretShooter/AimLine", new Translation3d[] {turretOrigin, aimTip});
    Logger.recordOutput(
        "TurretShooter/TargetLine", new Translation3d[] {turretOrigin, virtualTarget3d});
  }

  private State nextState(AimSolution current) {
    if (request == Request.IDLE) {
      return State.IDLE;
    }
    var turretState = turret.getState();
    boolean turretHealthy =
        turretState == Turret.State.MOVING || turretState == Turret.State.AT_GOAL;
    boolean reachable =
        Turret.wrap(
                current.turretAngle(),
                turret.getAngle(),
                TurretConstants.MIN_ANGLE,
                TurretConstants.MAX_ANGLE)
            .reachable();
    if (!current.valid() || !reachable || !turretHealthy) {
      return State.NO_SHOT;
    }
    double aimError =
        Math.abs(new Rotation2d(turret.getAngle()).minus(current.turretAngle()).getDegrees());
    boolean aimed = aimError <= AIM_TOLERANCE.in(Degrees) && hood.atGoal();
    if (state == State.FEEDING && request == Request.SHOOT && aimed) {
      var flywheelState = flywheel.getState();
      if (flywheelState == Flywheel.State.AT_SPEED || flywheelState == Flywheel.State.RECOVERING) {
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
