package frc.robot.subsystems.pivotElevatorSubsystem;

import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Geometry.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Motors.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;

/**
 * The farther we extend the carriage, the harder it is to start and stop a swing. We account for
 * that in sim. We leave out the extra forces from swinging and extending at the same time, so check
 * the gains on the robot.
 */
public final class PivotElevatorDynamics {
    /** Feedforward voltages for the three joints. */
    public record JointVoltages(Voltage pivot, Voltage telescope, Voltage wrist) {}

    private static final double GRAVITY = 9.80665;
    private static final int SIM_SUBSTEPS = 10;

    private final double baseMass = BASE_MASS.in(Kilograms);
    private final double baseCom = BASE_COM.in(Meters);
    private final double baseMoi = BASE_MOI.in(KilogramSquareMeters);
    private final double carriageMass = CARRIAGE_MASS.in(Kilograms);
    private final double carriageCom = CARRIAGE_COM.in(Meters);
    private final double wristMass = WRIST_MASS.in(Kilograms);
    private final double wristCom = WRIST_COM.in(Meters);
    private final double wristMoi = WRIST_MOI.in(KilogramSquareMeters);
    private final double retracted = RETRACTED_LENGTH.in(Meters);

    // Physics needs the pulley pitch radius in meters. One turn moves the belt by one pitch
    // circumference.
    private final double pitchRadius = TELESCOPE_TRAVEL_PER_REVOLUTION.in(Meters) / (2.0 * Math.PI);

    private final double pivotRotorInertia =
            2.0
                    * KRAKEN_X60_ROTOR_MOI.in(KilogramSquareMeters)
                    * PIVOT_GEAR_RATIO
                    * PIVOT_GEAR_RATIO;
    private final double telescopeRotorMass =
            2.0
                    * KRAKEN_X60_ROTOR_MOI.in(KilogramSquareMeters)
                    * Math.pow(TELESCOPE_GEAR_RATIO / pitchRadius, 2);
    private final double wristRotorInertia =
            KRAKEN_X44_ROTOR_MOI.in(KilogramSquareMeters) * WRIST_GEAR_RATIO * WRIST_GEAR_RATIO;

    /** Voltages that hold all three joints still against gravity. */
    public JointVoltages gravityFeedforward(Angle pivot, Distance extension, Angle wrist) {
        var load = gravity(pivot.in(Radians), extension.in(Meters), wrist.in(Radians));
        return new JointVoltages(
                Volts.of(PIVOT_MOTORS.getVoltage(load[0] / PIVOT_GEAR_RATIO, 0.0)),
                Volts.of(
                        TELESCOPE_MOTORS.getVoltage(
                                load[1] * pitchRadius / TELESCOPE_GEAR_RATIO, 0.0)),
                Volts.of(WRIST_MOTOR.getVoltage(load[2] / WRIST_GEAR_RATIO, 0.0)));
    }

    /**
     * Advances the model by dt with RK4, clamping at the joint limits. State is {pivot rad,
     * extension m, wrist rad, pivot rad/s, extension m/s, wrist rad/s}.
     */
    public double[] simulate(
            double[] state,
            double pivotVolts,
            double telescopeVolts,
            double wristVolts,
            double dt) {
        var h = dt / SIM_SUBSTEPS;
        var x = state.clone();
        double[] volts = {pivotVolts, telescopeVolts, wristVolts};
        for (int i = 0; i < SIM_SUBSTEPS; i++) {
            var k1 = derivative(x, volts);
            var k2 = derivative(add(x, k1, h / 2.0), volts);
            var k3 = derivative(add(x, k2, h / 2.0), volts);
            var k4 = derivative(add(x, k3, h), volts);
            for (int j = 0; j < 6; j++) {
                x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            }
            clamp(x, 0, 3, PIVOT_MIN.in(Radians), PIVOT_MAX.in(Radians));
            clamp(x, 1, 4, MIN_EXTENSION.in(Meters), MAX_EXTENSION.in(Meters));
            clamp(x, 2, 5, WRIST_MIN.in(Radians), WRIST_MAX.in(Radians));
        }
        return x;
    }

    // {pivot torque N*m, telescope force N, wrist torque N*m} needed to hold against gravity.
    private double[] gravity(double pivot, double extension, double wrist) {
        var wristTerm = wristMass * wristCom * Math.cos(pivot + wrist);
        var armTerm =
                (baseMass * baseCom
                                + carriageMass * (carriageCom + extension)
                                + wristMass * (retracted + extension))
                        * Math.cos(pivot);
        return new double[] {
            GRAVITY * (armTerm + wristTerm),
            (carriageMass + wristMass) * GRAVITY * Math.sin(pivot),
            GRAVITY * wristTerm
        };
    }

    private double[] derivative(double[] x, double[] volts) {
        var pivot = x[0];
        var extension = x[1];
        var wrist = x[2];
        var pivotRate = x[3];
        var extensionRate = x[4];
        var wristRate = x[5];
        var load = gravity(pivot, extension, wrist);

        var reach = retracted + extension;
        var wristInertia = wristMoi + wristMass * wristCom * wristCom;
        var pivotInertia =
                baseMoi
                        + carriageMass * Math.pow(carriageCom + extension, 2)
                        + wristMass * (reach * reach + 2.0 * reach * wristCom * Math.cos(wrist))
                        + wristInertia
                        + pivotRotorInertia;
        var pivotTorque =
                PIVOT_GEAR_RATIO
                        * PIVOT_MOTORS.getTorque(
                                PIVOT_MOTORS.getCurrent(pivotRate * PIVOT_GEAR_RATIO, volts[0]));

        var motorSpeed = extensionRate / pitchRadius * TELESCOPE_GEAR_RATIO;
        var telescopeForce =
                TELESCOPE_GEAR_RATIO
                        * TELESCOPE_MOTORS.getTorque(
                                TELESCOPE_MOTORS.getCurrent(motorSpeed, volts[1]))
                        / pitchRadius;

        var wristTorque =
                WRIST_GEAR_RATIO
                        * WRIST_MOTOR.getTorque(
                                WRIST_MOTOR.getCurrent(wristRate * WRIST_GEAR_RATIO, volts[2]));

        return new double[] {
            pivotRate,
            extensionRate,
            wristRate,
            (pivotTorque - load[0]) / pivotInertia,
            (telescopeForce - load[1]) / (carriageMass + wristMass + telescopeRotorMass),
            (wristTorque - load[2]) / (wristInertia + wristRotorInertia)
        };
    }

    private static double[] add(double[] x, double[] dx, double scale) {
        var out = new double[x.length];
        for (int i = 0; i < x.length; i++) {
            out[i] = x[i] + dx[i] * scale;
        }
        return out;
    }

    private static void clamp(double[] x, int position, int velocity, double min, double max) {
        if (x[position] < min) {
            x[position] = min;
            x[velocity] = Math.max(0.0, x[velocity]);
        } else if (x[position] > max) {
            x[position] = max;
            x[velocity] = Math.min(0.0, x[velocity]);
        }
    }
}
