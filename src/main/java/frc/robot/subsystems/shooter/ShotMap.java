package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/** Interpolating lookup from distance to target to flywheel speed and hood angle. */
public final class ShotMap {
  /** One shot setpoint. */
  public record ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle) {}

  private final InterpolatingDoubleTreeMap speedRpmByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap hoodDegreesByMeters = new InterpolatingDoubleTreeMap();

  /** Adds a measured shot. Returns this map for chaining. */
  public ShotMap put(Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle) {
    speedRpmByMeters.put(distance.in(Meters), flywheelSpeed.in(RPM));
    hoodDegreesByMeters.put(distance.in(Meters), hoodAngle.in(Degrees));
    return this;
  }

  /** Interpolated shot for a distance (clamped to the measured range). */
  public ShotParameters get(Distance distance) {
    double meters = distance.in(Meters);
    return new ShotParameters(
        RPM.of(speedRpmByMeters.get(meters)), Degrees.of(hoodDegreesByMeters.get(meters)));
  }
}
