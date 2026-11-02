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
