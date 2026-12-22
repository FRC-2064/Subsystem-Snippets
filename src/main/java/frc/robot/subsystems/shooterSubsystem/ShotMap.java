package frc.robot.subsystems.shooterSubsystem;

import static org.wpilib.units.Units.*;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Interpolates flywheel speed, hood angle and time of flight from distance to the target. Measure
 * real times of flight on the robot (with video or timing gates), since a table of zeros turns off
 * shoot-on-the-move lead.
 */
public final class ShotMap {
    /** One shot setpoint at a given distance. */
    public record ShotParameters(
            AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {}

    private final InterpolatingDoubleTreeMap speedRpmByFeet = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap hoodDegreesByFeet = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap tofSecondsByFeet = new InterpolatingDoubleTreeMap();
    private double minFeet = Double.POSITIVE_INFINITY;
    private double maxFeet = Double.NEGATIVE_INFINITY;

    /** Adds a measured shot to the table and returns this map for chaining. */
    public ShotMap put(
            Distance distance, AngularVelocity flywheelSpeed, Angle hoodAngle, Time timeOfFlight) {
        var feet = distance.in(Feet);
        speedRpmByFeet.put(feet, flywheelSpeed.in(RPM));
        hoodDegreesByFeet.put(feet, hoodAngle.in(Degrees));
        tofSecondsByFeet.put(feet, timeOfFlight.in(Seconds));
        minFeet = Math.min(minFeet, feet);
        maxFeet = Math.max(maxFeet, feet);
        return this;
    }

    /** Returns the interpolated shot for this distance, clamped to our measured range. */
    public ShotParameters get(Distance distance) {
        var feet = distance.in(Feet);
        return new ShotParameters(
                RPM.of(speedRpmByFeet.get(feet)),
                Degrees.of(hoodDegreesByFeet.get(feet)),
                Seconds.of(tofSecondsByFeet.get(feet)));
    }

    /** Shortest measured shot distance. */
    public Distance minDistance() {
        return Feet.of(minFeet);
    }

    /** Longest measured shot distance. */
    public Distance maxDistance() {
        return Feet.of(maxFeet);
    }
}
