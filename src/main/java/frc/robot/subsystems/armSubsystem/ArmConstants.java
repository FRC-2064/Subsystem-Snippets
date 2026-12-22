package frc.robot.subsystems.armSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/** These values are for the example. Measure the arm and tune it on your robot. */
public final class ArmConstants {
    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int MOTOR_ID = 17;
        public static final int CANCODER_ID = 16;
        public static final boolean MOTOR_INVERTED = false;
        public static final boolean CANCODER_CLOCKWISE_POSITIVE = false;

        /** Set so the CANcoder reads 0 with the arm level. */
        public static final Angle CANCODER_OFFSET = Rotations.of(0.0);

        public static final Current STATOR_LIMIT = Amps.of(60);
        public static final Current SUPPLY_LIMIT = Amps.of(40);
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Geometry {
        /** Motor rotations per arm rotation. */
        public static final double GEAR_RATIO = 60.0;

        /** Angles are measured from horizontal (0 = level, positive = up). */
        public static final Angle MIN_ANGLE = Degrees.of(-10);

        public static final Angle MAX_ANGLE = Degrees.of(115);
        public static final Distance ARM_LENGTH = Inches.of(20);
    }

    /** These example gains use arm rotations, seconds and volts. */
    public static final class Gains {
        // Run SysId on the arm to find S, G, V and A. Arm_Cosine scales G by cos(angle)
        // since gravity pulls hardest when the arm is horizontal.
        public static final double S = 0.15; // Static friction
        public static final double G = 0.40; // Gravity at horizontal
        public static final double V = 7.0; // Velocity
        public static final double A = 0.10; // Acceleration

        // We leave I at zero. If the arm droops below target, check G before adding integral.
        public static final double P = 60.0;
        public static final double D = 2.0;
    }

    public static final class Motion {
        public static final AngularVelocity CRUISE_VELOCITY = RotationsPerSecond.of(1.0);
        public static final AngularAcceleration ACCELERATION = RotationsPerSecondPerSecond.of(3.0);
        public static final Angle TOLERANCE = Degrees.of(1.0);
        public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
        public static final Time MOVE_TIMEOUT = Seconds.of(2);
        public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2.0);
        public static final Current JAM_CURRENT = Amps.of(50);
        public static final Time JAM_DEBOUNCE = Seconds.of(0.5);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config SYSID_CONFIG =
                new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3), Seconds.of(10));
        public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(10);
    }

    public static final class Simulation {
        public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
        public static final MomentOfInertia ARM_MOI = KilogramSquareMeters.of(0.5);
        public static final Angle SIM_STARTING_ANGLE = Geometry.MIN_ANGLE;
    }
}
