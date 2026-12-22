package frc.robot.subsystems.extensionIntakeSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Extension intake constants based on 2064's 2026 REBUILT rack-and-pinion slide and rollers.
 * Measure and tune the gains, limits and detection thresholds on your robot.
 */
public final class ExtensionIntakeConstants {
    public static final class Extension {
        public static final class Motors {
            public static final CANBus BUS = Constants.CAN.CANIVORE;
            public static final int MOTOR_ID = 30;
            public static final boolean MOTOR_INVERTED = false;
            public static final Current STATOR_LIMIT = Amps.of(50);
            public static final Current SUPPLY_LIMIT = Amps.of(40);
            public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
            public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
        }

        public static final class Geometry {
            public static final Distance MIN_EXTENSION = Inches.zero();
            public static final Distance MAX_EXTENSION = Inches.of(4.5);
            public static final double GEAR_RATIO = 12.0;

            // A 14-tooth, 10 diametral pitch pinion has a 1.4-inch pitch diameter.
            public static final Distance PINION_PITCH_DIAMETER = Inches.of(1.4);
            public static final Distance TRAVEL_PER_REVOLUTION =
                    PINION_PITCH_DIAMETER.times(Math.PI);
            public static final double ROTOR_ROTATIONS_PER_INCH =
                    GEAR_RATIO / TRAVEL_PER_REVOLUTION.in(Inches);
        }

        /** These example gains use inches, seconds and volts. */
        public static final class Gains {
            // Run SysId on the slide to get S, V and A. It runs horizontally, so there's no G.
            public static final double S = 0.15;
            public static final double V = 0.1524;
            public static final double A = 0.00127;

            public static final double P = 3.048;
            public static final double D = 0.0254;
        }

        public static final class Motion {
            public static final LinearVelocity CRUISE_VELOCITY = InchesPerSecond.of(40);
            public static final LinearAcceleration ACCELERATION = InchesPerSecondPerSecond.of(200);
            public static final Distance TOLERANCE = Inches.of(0.15);
            public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
            public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
            public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.3);
            public static final Current JAM_CURRENT = Amps.of(40);
            public static final Time JAM_DEBOUNCE = Seconds.of(0.4);
        }

        public static final class Homing {
            public static final Voltage HOMING_VOLTAGE = Volts.of(-1.0);
            public static final Current HOMING_CURRENT = Amps.of(20);
            public static final Time HOMING_DEBOUNCE = Seconds.of(0.2);
            public static final Time HOMING_TIMEOUT = Seconds.of(3);
        }

        public static final class SysId {
            public static final SysIdRoutine.Config SYSID_CONFIG =
                    new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2), Seconds.of(5));
            public static final Distance SYSID_LIMIT_MARGIN = Inches.of(0.5);
        }

        public static final class Simulation {
            public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
            public static final Mass SLIDE_MASS = Pounds.of(6);
        }
    }

    public static final class Rollers {
        public static final class Motors {
            public static final CANBus BUS = Constants.CAN.CANIVORE;
            public static final int MOTOR_ID = 31;
            public static final boolean MOTOR_INVERTED = false;
            public static final double GEAR_RATIO = 1.5;
            public static final Current STATOR_LIMIT = Amps.of(60);
            public static final Current SUPPLY_LIMIT = Amps.of(40);
            public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
            public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
        }

        public static final class Control {
            public static final Voltage INTAKE_VOLTAGE = Volts.of(7.8);
            public static final Voltage EJECT_VOLTAGE = Volts.of(-3);
            public static final Voltage HOLD_VOLTAGE = Volts.zero();
            // Ignore the initial current spike while the rollers get up to speed.
            public static final Time SPINUP_GRACE = Seconds.of(0.25);
            public static final Current PIECE_CURRENT = Amps.of(40);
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
