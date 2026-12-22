package frc.robot.subsystems.doubleArmSubsystem;

import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Geometry.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Motors.*;
import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

/**
 * Try holding a weight close to your chest, then straighten your arm. The same thing happens to the
 * shoulder motor when we extend the elbow. We use both joint angles to figure out how much voltage
 * it takes to hold still.
 */
public final class DoubleArmDynamics {
    /** Feedforward voltages for both joints. */
    public record JointVoltages(Voltage shoulder, Voltage elbow) {}

    private static final double GRAVITY = 9.80665;
    private static final int SIM_SUBSTEPS = 10;

    private final double m1 = SHOULDER_MASS.in(Kilograms);
    private final double m2 = ELBOW_MASS.in(Kilograms);
    private final double l1 = SHOULDER_LENGTH.in(Meters);
    private final double r1 = SHOULDER_COM.in(Meters);
    private final double r2 = ELBOW_COM.in(Meters);
    private final double i1 = SHOULDER_MOI.in(KilogramSquareMeters);
    private final double i2 = ELBOW_MOI.in(KilogramSquareMeters);

    /** Voltages that hold both links still against gravity at the given joint angles. */
    public JointVoltages gravityFeedforward(Angle shoulder, Angle elbow) {
        var torque = gravityTorque(shoulder.in(Radians), elbow.in(Radians));
        return new JointVoltages(
                Volts.of(SHOULDER_MOTOR.getVoltage(torque[0] / SHOULDER_GEAR_RATIO, 0.0)),
                Volts.of(ELBOW_MOTOR.getVoltage(torque[1] / ELBOW_GEAR_RATIO, 0.0)));
    }

    /**
     * Advances the arm by dt with RK4, clamping at the joint limits. State is {shoulder rad, elbow
     * rad, shoulder rad/s, elbow rad/s}.
     */
    public double[] simulate(
            double[] state, double shoulderVolts, double elbowVolts, double dtSeconds) {
        var h = dtSeconds / SIM_SUBSTEPS;
        var x = state.clone();
        for (int i = 0; i < SIM_SUBSTEPS; i++) {
            var k1 = derivative(x, shoulderVolts, elbowVolts);
            var k2 = derivative(add(x, k1, h / 2.0), shoulderVolts, elbowVolts);
            var k3 = derivative(add(x, k2, h / 2.0), shoulderVolts, elbowVolts);
            var k4 = derivative(add(x, k3, h), shoulderVolts, elbowVolts);
            for (int j = 0; j < 4; j++) {
                x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            }
            clamp(x, 0, 2, SHOULDER_MIN.in(Radians), SHOULDER_MAX.in(Radians));
            clamp(x, 1, 3, ELBOW_MIN.in(Radians), ELBOW_MAX.in(Radians));
        }
        return x;
    }

    private double[] gravityTorque(double shoulder, double elbow) {
        var elbowTerm = m2 * r2 * GRAVITY * Math.cos(shoulder + elbow);
        return new double[] {
            (m1 * r1 + m2 * l1) * GRAVITY * Math.cos(shoulder) + elbowTerm, elbowTerm
        };
    }

    private double[] derivative(double[] x, double shoulderVolts, double elbowVolts) {
        var elbow = x[1];
        var w1 = x[2];
        var w2 = x[3];
        var c2 = Math.cos(elbow);
        var s2 = Math.sin(elbow);

        var m11 = m1 * r1 * r1 + i1 + m2 * (l1 * l1 + r2 * r2 + 2.0 * l1 * r2 * c2) + i2;
        var m12 = m2 * (r2 * r2 + l1 * r2 * c2) + i2;
        var m22 = m2 * r2 * r2 + i2;

        var h1 = -m2 * l1 * r2 * s2 * (2.0 * w1 * w2 + w2 * w2);
        var h2 = m2 * l1 * r2 * s2 * w1 * w1;
        var g = gravityTorque(x[0], elbow);

        var tau1 =
                SHOULDER_GEAR_RATIO
                        * SHOULDER_MOTOR.getTorque(
                                SHOULDER_MOTOR.getCurrent(w1 * SHOULDER_GEAR_RATIO, shoulderVolts));
        var tau2 =
                ELBOW_GEAR_RATIO
                        * ELBOW_MOTOR.getTorque(
                                ELBOW_MOTOR.getCurrent(w2 * ELBOW_GEAR_RATIO, elbowVolts));

        var b1 = tau1 - h1 - g[0];
        var b2 = tau2 - h2 - g[1];
        var det = m11 * m22 - m12 * m12;
        var a1 = (m22 * b1 - m12 * b2) / det;
        var a2 = (m11 * b2 - m12 * b1) / det;
        return new double[] {w1, w2, a1, a2};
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
