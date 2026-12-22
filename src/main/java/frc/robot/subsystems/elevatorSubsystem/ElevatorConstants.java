package frc.robot.subsystems.elevatorSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/** These values are for the example. Measure the elevator and tune it on your robot. */
public final class ElevatorConstants {
    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int LEADER_ID = 10;
        public static final int FOLLOWER_ID = 11;
        public static final boolean LEADER_INVERTED = false;
        public static final boolean FOLLOWER_OPPOSED = true;
        public static final Current STATOR_LIMIT = Amps.of(80);
        public static final Current SUPPLY_LIMIT = Amps.of(60);
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Geometry {
        public static final Distance MIN_HEIGHT = Feet.zero();
        public static final Distance MAX_HEIGHT = Feet.of(6);
        public static final double GEAR_RATIO = 5.0;

        // Each tooth moves the belt one pitch. Here the carriage moves with the belt.
        public static final Distance BELT_PITCH = Millimeters.of(5);
        public static final int PULLEY_TEETH = 28;
        public static final Distance TRAVEL_PER_REVOLUTION = BELT_PITCH.times(PULLEY_TEETH);
        public static final double ROTOR_ROTATIONS_PER_FOOT =
                GEAR_RATIO / TRAVEL_PER_REVOLUTION.in(Feet);
    }

    /** These example gains use feet, seconds and volts. */
    public static final class Gains {
        // Run SysId on the elevator to get S, G, V and A.
        public static final double S = 0.10; // Static friction
        public static final double G = 0.35; // Gravity
        public static final double V = 1.2192; // Velocity
        public static final double A = 0.03048; // Acceleration

        // We almost never use I. If the elevator sags, check G first. Letting error
        // build up while we're moving can cause us to overshoot the level we want.
        public static final double P = 12.192;
        public static final double D = 0.3048;
    }

    public static final class Motion {
        public static final LinearVelocity CRUISE_VELOCITY = FeetPerSecond.of(8.2);
        public static final LinearAcceleration ACCELERATION = FeetPerSecondPerSecond.of(26.25);
        public static final Distance TOLERANCE = Inches.of(0.5);
        public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
        public static final Time MOVE_TIMEOUT = Seconds.of(3);
        public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.5);
        public static final Current JAM_CURRENT = Amps.of(70);
        public static final Time JAM_DEBOUNCE = Seconds.of(0.5);
    }

    public static final class Homing {
        public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
        public static final Current HOMING_CURRENT = Amps.of(25);
        public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
        public static final Time HOMING_TIMEOUT = Seconds.of(4);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config SYSID_CONFIG =
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(4), Seconds.of(10));
        public static final Distance SYSID_LIMIT_MARGIN = Inches.of(4);
    }

    public static final class Simulation {
        public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
        public static final Mass CARRIAGE_MASS = Pounds.of(15);
    }
}
