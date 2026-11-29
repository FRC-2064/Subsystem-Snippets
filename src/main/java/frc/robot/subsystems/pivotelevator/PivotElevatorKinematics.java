package frc.robot.subsystems.pivotelevator;

import static org.wpilib.units.Units.*;

import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;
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
  private final double pivotMin;
  private final double pivotMax;
  private final double wristMin;
  private final double wristMax;

  public PivotElevatorKinematics(
      Distance retractedLength,
      Distance maxExtension,
      Distance maxHeight,
      Distance maxReach,
      Angle pivotMin,
      Angle pivotMax,
      Angle wristMin,
      Angle wristMax) {
    this.retractedLength = retractedLength.in(Meters);
    this.maxExtension = maxExtension.in(Meters);
    this.maxHeight = maxHeight.in(Meters);
    this.maxReach = maxReach.in(Meters);
    this.pivotMin = pivotMin.in(Radians);
    this.pivotMax = pivotMax.in(Radians);
    this.wristMin = wristMin.in(Radians);
    this.wristMax = wristMax.in(Radians);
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

  /**
   * Joint pose that puts the wrist axis at a point with the end effector at an angle, or empty if
   * outside joint limits or the height/reach envelope.
   */
  public Optional<JointPose> inverse(Translation2d wristPoint, Angle endEffectorAngle) {
    double pivot = Math.atan2(wristPoint.getY(), wristPoint.getX());
    double extension = Math.hypot(wristPoint.getX(), wristPoint.getY()) - retractedLength;
    double wrist = MathUtil.angleModulus(endEffectorAngle.in(Radians) - pivot);
    if (pivot < pivotMin || pivot > pivotMax || wrist < wristMin || wrist > wristMax) {
      return Optional.empty();
    }
    double allowed = maxExtension(Radians.of(pivot)).in(Meters);
    if (extension < 0.0 || extension > allowed) {
      return Optional.empty();
    }
    return Optional.of(new JointPose(Radians.of(pivot), Meters.of(extension), Radians.of(wrist)));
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

  /**
   * Tightest extension limit across the arc between two pivot angles, including horizontal (0°) and
   * vertical (90°) if the move sweeps across them.
   */
  public Distance maxExtensionAcross(Angle startPivot, Angle endPivot) {
    double a = startPivot.in(Radians);
    double b = endPivot.in(Radians);
    double lo = Math.min(a, b);
    double hi = Math.max(a, b);
    double limit = Math.min(maxExtension(startPivot).in(Meters), maxExtension(endPivot).in(Meters));
    if (lo < 0.0 && hi > 0.0) {
      limit = Math.min(limit, maxExtension(Radians.of(0.0)).in(Meters));
    }
    if (lo < Math.PI / 2.0 && hi > Math.PI / 2.0) {
      limit = Math.min(limit, maxExtension(Radians.of(Math.PI / 2.0)).in(Meters));
    }
    return Meters.of(limit);
  }
}
