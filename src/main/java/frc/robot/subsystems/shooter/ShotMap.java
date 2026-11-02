package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.*;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Interpolating lookup from distance to target to flywheel speed, hood angle, and time of flight.
 * Time of flight drives shoot-on-the-move lead; measure it (video or timing gates), since a table
 * of zeros turns the lead off.
 */
public final class ShotMap {
  /** One shot setpoint. */
  public record ShotParameters(AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {}

  private final InterpolatingDoubleTreeMap speedRpmByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap hoodDegreesByMeters = new InterpolatingDoubleTreeMap();
  private final InterpolatingDoubleTreeMap tofSecondsByMeters = new InterpolatingDoubleTreeMap();
  private double minMeters = Double.POSITIVE_INFINITY;
  private double maxMeters = Double.NEGATIVE_INFINITY;

  /** Adds a measured shot. Returns this map for chaining. */
  public ShotMap put(
      Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {
    double meters = distance.in(Meters);
    speedRpmByMeters.put(meters, flywheelSpeed.in(RPM));
    hoodDegreesByMeters.put(meters, hoodAngle.in(Degrees));
    tofSecondsByMeters.put(meters, timeOfFlight.in(Seconds));
    minMeters = Math.min(minMeters, meters);
    maxMeters = Math.max(maxMeters, meters);
    return this;
  }

  /** Interpolated shot for a distance (clamped to the measured range). */
  public ShotParameters get(Distance distance) {
    double meters = distance.in(Meters);
    return new ShotParameters(
        RPM.of(speedRpmByMeters.get(meters)),
        Degrees.of(hoodDegreesByMeters.get(meters)),
        Seconds.of(tofSecondsByMeters.get(meters)));
  }

  /** Shortest measured distance. */
  public Distance minDistance() {
    return Meters.of(minMeters);
  }

  /** Longest measured distance. */
  public Distance maxDistance() {
    return Meters.of(maxMeters);
  }
}
