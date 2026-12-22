package frc.robot.subsystems.doubleArmSubsystem;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * Two-link planar kinematics. Shoulder angle is measured from horizontal, and elbow angle is
 * relative to the first link (0 = straight). End-effector points are (x forward, z up) from the
 * shoulder pivot, stored in a Translation2d as (x, y = z) in meters.
 */
public final class DoubleArmKinematics {
    /** Joint angles: shoulder from horizontal, elbow relative to the first link. */
    public record JointAngles(Angle shoulder, Angle elbow) {}

    private final double shoulderLength;
    private final double elbowLength;
    private final boolean elbowUp;
    private final double shoulderMin;
    private final double shoulderMax;
    private final double elbowMin;
    private final double elbowMax;

    public DoubleArmKinematics(
            Distance shoulderLength,
            Distance elbowLength,
            boolean elbowUp,
            Angle shoulderMin,
            Angle shoulderMax,
            Angle elbowMin,
            Angle elbowMax) {
        this.shoulderLength = shoulderLength.in(Meters);
        this.elbowLength = elbowLength.in(Meters);
        this.elbowUp = elbowUp;
        this.shoulderMin = shoulderMin.in(Radians);
        this.shoulderMax = shoulderMax.in(Radians);
        this.elbowMin = elbowMin.in(Radians);
        this.elbowMax = elbowMax.in(Radians);
    }

    /** End-effector position for the given joint angles. */
    public Translation2d forward(JointAngles joints) {
        var shoulder = joints.shoulder().in(Radians);
        var absoluteElbow = shoulder + joints.elbow().in(Radians);
        return new Translation2d(
                shoulderLength * Math.cos(shoulder) + elbowLength * Math.cos(absoluteElbow),
                shoulderLength * Math.sin(shoulder) + elbowLength * Math.sin(absoluteElbow));
    }

    /**
     * Joint angles that reach a point inside joint limits, or empty if the point is out of reach.
     */
    public Optional<JointAngles> inverse(Translation2d point) {
        var x = point.getX();
        var z = point.getY();
        var cosElbow =
                (x * x + z * z - shoulderLength * shoulderLength - elbowLength * elbowLength)
                        / (2.0 * shoulderLength * elbowLength);
        if (cosElbow < -1.0 || cosElbow > 1.0) {
            return Optional.empty();
        }
        // A negative relative elbow angle keeps the elbow above the line to the target.
        var elbow = (elbowUp ? -1.0 : 1.0) * Math.acos(cosElbow);
        var shoulder =
                MathUtil.angleModulus(
                        Math.atan2(z, x)
                                - Math.atan2(
                                        elbowLength * Math.sin(elbow),
                                        shoulderLength + elbowLength * Math.cos(elbow)));
        if (shoulder < shoulderMin
                || shoulder > shoulderMax
                || elbow < elbowMin
                || elbow > elbowMax) {
            return Optional.empty();
        }
        return Optional.of(new JointAngles(Radians.of(shoulder), Radians.of(elbow)));
    }
}
