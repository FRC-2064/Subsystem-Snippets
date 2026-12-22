package frc.robot.subsystems.shooterSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * These values follow our 2026 REBUILT shooter (two Kraken X60s on the flywheel and one Kraken X44
 * on the hood). Measure your own shot map and tune the gains on your robot.
 */
public final class ShooterConstants {
    public static final class Signals {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Shots {
        /**
         * Measure these on our robot. Two shots at the same RPM can have different flight times.
         */
        public static final ShotMap SHOT_MAP =
                new ShotMap()
                        .put(Feet.of(5), RPM.of(2600), Degrees.of(2), Seconds.of(0.55))
                        .put(Feet.of(8), RPM.of(3000), Degrees.of(6), Seconds.of(0.75))
                        .put(Feet.of(11.5), RPM.of(3500), Degrees.of(10), Seconds.of(0.95))
                        .put(Feet.of(15), RPM.of(4000), Degrees.of(14), Seconds.of(1.15))
                        .put(Feet.of(18), RPM.of(4600), Degrees.of(18), Seconds.of(1.35));
    }

    public static final class Flywheel {
        public static final class Motors {
            public static final int LEADER_ID = 35;
            public static final int FOLLOWER_ID = 36;
            public static final boolean LEADER_INVERTED = true;
            public static final boolean FOLLOWER_OPPOSED = true;
            public static final Current STATOR_LIMIT = Amps.of(100);
            public static final Current SUPPLY_LIMIT = Amps.of(60);
        }

        public static final class Geometry {
            // Motor rotations per flywheel rotation.
            public static final double GEAR_RATIO = 1.0;
        }

        /** These example gains use flywheel rotations per second and volts. */
        public static final class Gains {
            // Run SysId on the flywheel to get S, V and A.
            public static final double S = 0.20;
            public static final double V = 0.12;
            public static final double A = 0.01;
            public static final double P = 0.30;
        }

        public static final class Motion {
            public static final AngularVelocity MAX_VELOCITY = RPM.of(5500);
            public static final AngularVelocity TOLERANCE = RPM.of(100);
            public static final Time AT_SPEED_DEBOUNCE = Seconds.of(0.1);
        }

        public static final class SysId {
            public static final SysIdRoutine.Config SYSID_CONFIG =
                    new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10));
            // Stop SysId runs before the flywheel overspeeds.
            public static final AngularVelocity SYSID_MAX_VELOCITY = RPM.of(5000);
        }

        public static final class Simulation {
            public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
            public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.002);
        }
    }

    public static final class Hood {
        public static final class Motors {
            public static final int MOTOR_ID = 37;
            public static final int CANCODER_ID = 38;
            public static final boolean MOTOR_INVERTED = false;
            public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;
            public static final Angle CANCODER_OFFSET = Rotations.zero();
            public static final Current STATOR_LIMIT = Amps.of(20);
            public static final Current SUPPLY_LIMIT = Amps.of(20);
        }

        public static final class Geometry {
            // Two reduction stages: 24:12 then 160:10.
            public static final double GEAR_RATIO = (24.0 / 12.0) * (160.0 / 10.0);
            // Zero is the flattest shot we can make.
            public static final Angle MIN_ANGLE = Degrees.zero();
            public static final Angle MAX_ANGLE = Degrees.of(19.5);
            // Hood angle where its center of mass is level, used by Arm_Cosine feedforward.
            public static final Angle GRAVITY_OFFSET = Degrees.of(-30);
        }

        /** These example gains use hood rotations, seconds and volts. */
        public static final class Gains {
            // Run SysId on the hood to get S, G, V and A.
            public static final double S = 0.10;
            public static final double G = 0.10;
            public static final double V = 3.0;
            public static final double A = 0.02;
            public static final double P = 120.0;
            public static final double D = 1.0;
        }

        public static final class Motion {
            public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900);
            public static final AngularAcceleration ACCELERATION =
                    DegreesPerSecondPerSecond.of(1800);
            public static final Angle TOLERANCE = Degrees.of(0.5);
            public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
            public static final Time MOVE_TIMEOUT = Seconds.of(1);
            public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2);
            public static final Current JAM_CURRENT = Amps.of(18);
            public static final Time JAM_DEBOUNCE = Seconds.of(0.3);
        }

        public static final class SysId {
            public static final SysIdRoutine.Config SYSID_CONFIG =
                    new SysIdRoutine.Config(Volts.of(0.25).per(Second), Volts.of(1), Seconds.of(5));
            public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(2);
        }

        public static final class Simulation {
            public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
            public static final Distance SIM_LENGTH = Inches.of(6);
            public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.007);
        }
    }
}
