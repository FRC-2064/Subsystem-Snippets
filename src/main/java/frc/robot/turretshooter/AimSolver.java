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
 *   <li>Turret angle, flywheel speed, and hood angle come from the virtual target and the shot map.
 *       The solution is invalid if the distance is outside the shot map or did not converge.
 *   <li>Turret velocity feedforward = rate the virtual target's bearing changes as the turret
 *       moves, minus the robot's yaw rate (both relative to the field).
 * </ol>
 */
public final class AimSolver {
  /**
   * @param turretAngle robot-relative turret angle (turret-zero convention applied)
   * @param distance distance to the virtual target
   * @param turretVelocity robot-relative angular velocity the turret must move at to stay on target
   *     (bearing rate − yaw rate), for the turret's velocity feedforward
   * @param virtualTarget field position actually aimed at
   */
  public record AimSolution(
      Rotation2d turretAngle,
      Distance distance,
      AngularVelocity flywheelSpeed,
      Angle hoodAngle,
      AngularVelocity turretVelocity,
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
  public AimSolution solve(
      Pose2d robotPose, ChassisVelocities fieldVelocity, Translation2d target) {
    Rotation2d heading =
        robotPose.getRotation().plus(Rotation2d.fromRadians(fieldVelocity.omega * latencySeconds));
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
    // d/dt of atan2(r) with r = target − turret and dr/dt = −v (the target is fixed).
    double rangeSquared = toTarget.getX() * toTarget.getX() + toTarget.getY() * toTarget.getY();
    double bearingRate =
        rangeSquared > 1e-9 ? (toTarget.getY() * vx - toTarget.getX() * vy) / rangeSquared : 0.0;

    ShotParameters shot = shotMap.get(Meters.of(distance));
    boolean inRange =
        distance >= shotMap.minDistance().in(Meters)
            && distance <= shotMap.maxDistance().in(Meters);
    return new AimSolution(
        turretAngle,
        Meters.of(distance),
        shot.flywheelSpeed(),
        shot.hoodAngle(),
        RadiansPerSecond.of(bearingRate - fieldVelocity.omega),
        virtualTarget,
        converged && inRange);
  }
}
