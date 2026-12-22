package frc.robot.turretShooter;

import static org.wpilib.units.Units.*;

import frc.robot.subsystems.shooterSubsystem.ShotMap;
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
 * If we drive left while we shoot, the ball leaves the robot moving left too. We aim a little to
 * the right. How far depends on how long the ball is in the air.
 */
public final class AimSolver {
    /**
     * @param turretAngle robot-relative turret angle (turret-zero convention applied)
     * @param distance distance to the virtual target
     * @param turretVelocity robot-relative angular velocity the turret must move at to stay on
     *     target (bearing rate − yaw rate), for the turret's velocity feedforward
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
                    Feet.zero(),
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
        var heading =
                robotPose
                        .getRotation()
                        .plus(Rotation2d.fromRadians(fieldVelocity.omega * latencySeconds));
        var mount = turretOffset.rotateBy(heading);

        // The turret is off center, so it moves even if we just turn in place.
        var vx = fieldVelocity.vx - fieldVelocity.omega * mount.getY();
        var vy = fieldVelocity.vy + fieldVelocity.omega * mount.getX();
        if (Math.hypot(vx, vy) < minLeadSpeed) {
            vx = 0.0;
            vy = 0.0;
        }
        var velocity = new Translation2d(vx, vy);
        // We already rotated the mount to the release heading. Only translate the
        // robot center here or we'll count that rotation twice.
        var centerVelocity = new Translation2d(fieldVelocity.vx, fieldVelocity.vy);
        var turretPosition =
                robotPose.getTranslation().plus(centerVelocity.times(latencySeconds)).plus(mount);

        var virtualTarget = target;
        var distance = target.getDistance(turretPosition);
        var converged = false;
        // Leading changes the distance, which changes the flight time. Look it up again
        // until the distance stops changing enough to matter.
        for (int i = 0; i < iterations; i++) {
            var timeOfFlight = shotMap.get(Meters.of(distance)).timeOfFlight().in(Seconds);
            virtualTarget = target.minus(velocity.times(timeOfFlight));
            var next = virtualTarget.getDistance(turretPosition);
            var settled = Math.abs(next - distance) < toleranceMeters;
            distance = next;
            if (settled) {
                converged = true;
                break;
            }
        }

        var toTarget = virtualTarget.minus(turretPosition);
        var fieldBearing = new Rotation2d(Math.atan2(toTarget.getY(), toTarget.getX()));
        var turretAngle = fieldBearing.minus(heading).minus(turretZero);
        // d/dt of atan2(r) with r = target − turret and dr/dt = −v (the target is fixed).
        var rangeSquared = toTarget.getX() * toTarget.getX() + toTarget.getY() * toTarget.getY();
        var bearingRate =
                rangeSquared > 1e-9
                        ? (toTarget.getY() * vx - toTarget.getX() * vy) / rangeSquared
                        : 0.0;

        var shot = shotMap.get(Meters.of(distance));
        var inRange =
                distance >= shotMap.minDistance().in(Meters)
                        && distance <= shotMap.maxDistance().in(Meters);
        return new AimSolution(
                turretAngle,
                Feet.of(Meters.of(distance).in(Feet)),
                shot.flywheelSpeed(),
                shot.hoodAngle(),
                RadiansPerSecond.of(bearingRate - fieldVelocity.omega),
                virtualTarget,
                converged && inRange);
    }
}
