package frc.robot.subsystems.rotatingIntakeSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Rotating intake constants sized for a 2024 CRESCENDO under-bumper ground intake. Pivot angles are
 * measured from horizontal (0 is level, positive swings up toward stow). Measure and tune these
 * values on your robot.
 */
public final class RotatingIntakeConstants {
    /**
     * Both styles use the Talon's Arm_Cosine gravity term, but a four-bar translates the intake
     * instead of swinging it like an arm so its rotational inertia is lower.
     */
    public enum PivotType {
        /** Single pivot; the whole intake swings like an arm. */
        SLAPDOWN(0.35, KilogramSquareMeters.of(0.12), Inches.of(14)),
        /** Parallel four-bar; the crank angle sets the gravity load with lower inertia. */
        FOUR_BAR(0.25, KilogramSquareMeters.of(0.08), Inches.of(10));

        /** Gravity feedforward at horizontal, in volts. */
        public final double g;

        public final MomentOfInertia simMoi;
        public final Distance simLength;

        PivotType(double g, MomentOfInertia simMoi, Distance simLength) {
            this.g = g;
            this.simMoi = simMoi;
            this.simLength = simLength;
        }
    }

    public static final class Pivot {
        public static final class Motors {
            public static final CANBus BUS = Constants.CAN.CANIVORE;
            public static final int MOTOR_ID = 28;
            public static final int CANCODER_ID = 26;
            public static final boolean MOTOR_INVERTED = false;
            public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
            // Set so the CANcoder reads 0 when the intake is horizontal.
            public static final Angle CANCODER_OFFSET = Rotations.zero();
            public static final Current STATOR_LIMIT = Amps.of(50);
            public static final Current SUPPLY_LIMIT = Amps.of(40);
            public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
            public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
        }

        public static final class Geometry {
            public static final PivotType PIVOT_TYPE = PivotType.SLAPDOWN;
            public static final double GEAR_RATIO = 45.0;
            public static final Angle MIN_ANGLE = Degrees.of(-10);
            public static final Angle MAX_ANGLE = Degrees.of(110);
        }

        /** These example gains use pivot rotations, seconds and volts. */
        public static final class Gains {
            // Run SysId on the pivot to get S, G, V and A.
            public static final double S = 0.15;
            public static final double G = Geometry.PIVOT_TYPE.g;
            public static final double V = 5.0;
            public static final double A = 0.05;

            // Leave I at zero and check G first if the pivot sags.
            public static final double P = 50.0;
            public static final double D = 1.0;
        }

        public static final class Motion {
            public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
            public static final AngularAcceleration ACCELERATION =
                    RotationsPerSecondPerSecond.of(5);
            public static final Angle TOLERANCE = Degrees.of(2);
            public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
            public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
            public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(3);
            public static final Current JAM_CURRENT = Amps.of(40);
            public static final Time JAM_DEBOUNCE = Seconds.of(0.4);
        }

        public static final class SysId {
            public static final SysIdRoutine.Config SYSID_CONFIG =
                    new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3), Seconds.of(10));
            public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10);
        }

        public static final class Simulation {
            public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
            public static final Angle SIM_STARTING_ANGLE = Geometry.MAX_ANGLE;
        }
    }

    public static final class Rollers {
        public static final class Motors {
            public static final CANBus BUS = Constants.CAN.CANIVORE;
            public static final int MOTOR_ID = 27;
            public static final boolean MOTOR_INVERTED = false;
            public static final double GEAR_RATIO = 2.0;
            public static final Current STATOR_LIMIT = Amps.of(60);
            public static final Current SUPPLY_LIMIT = Amps.of(40);
            public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
            public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
        }

        public static final class Control {
            public static final Voltage INTAKE_VOLTAGE = Volts.of(8);
            public static final Voltage EJECT_VOLTAGE = Volts.of(-6);
            public static final Voltage HOLD_VOLTAGE = Volts.of(1);
            // Ignore the initial current spike while the rollers get up to speed.
            public static final Time SPINUP_GRACE = Seconds.of(0.25);
            public static final Current PIECE_CURRENT = Amps.of(35);
            public static final AngularVelocity PIECE_VELOCITY = RotationsPerSecond.of(2);
            public static final Time PIECE_DEBOUNCE = Seconds.of(0.1);
            public static final Time EJECT_TIME = Seconds.of(0.5);
        }

        public static final class SysId {
            public static final SysIdRoutine.Config SYSID_CONFIG =
                    new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(6), Seconds.of(8));
        }

        public static final class Simulation {
            public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
            public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.001);
        }
    }
}
