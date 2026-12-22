package frc.robot.subsystems.climberSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/** These values are for the example. Measure the winch and tune it on your robot. */
public final class ClimberConstants {
    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int LEADER_ID = 55;
        public static final int FOLLOWER_ID = 56;
        public static final boolean LEADER_INVERTED = false;
        public static final boolean FOLLOWER_OPPOSED = true;
        public static final Current STATOR_LIMIT = Amps.of(100);
        public static final Current SUPPLY_LIMIT = Amps.of(60);
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Ratchet {
        // Set false if the winch relies on a non-backdrivable gearbox instead of a servo pawl.
        public static final boolean HAS_RATCHET_SERVO = true;
        public static final int RATCHET_PWM_CHANNEL = 0;
        public static final int RATCHET_ENGAGED_US = 1000;
        public static final int RATCHET_DISENGAGED_US = 2000;
        // Wait for the pawl to clear before driving upward so we don't bind against the teeth.
        public static final Time RATCHET_RELEASE_TIME = Seconds.of(0.15);
    }

    public static final class Geometry {
        public static final Distance MIN_EXTENSION = Feet.zero();
        public static final Distance MAX_EXTENSION = Feet.of(2);
        public static final Distance DEPLOY_EXTENSION = Inches.of(22);
        public static final Distance CLIMB_EXTENSION = Inches.of(2);
        public static final double GEAR_RATIO = 25.0;

        // One full turn of the winch drum wraps one circumference of strap or cable.
        public static final Distance DRUM_RADIUS = Inches.of(0.75);
        public static final Distance TRAVEL_PER_REVOLUTION = DRUM_RADIUS.times(2 * Math.PI);
        public static final double ROTOR_ROTATIONS_PER_FOOT =
                GEAR_RATIO / TRAVEL_PER_REVOLUTION.in(Feet);
    }

    /** Slot 0 gains for deploying and stowing unloaded, in feet, seconds and volts. */
    public static final class UnloadedGains {
        public static final double S = 0.25;
        public static final double V = 1.2192;
        public static final double A = 0.03048;
        public static final double P = 10.668;
        public static final double D = 0.1524;
    }

    /** Slot 1 gains for pulling the robot up under full weight, in feet, seconds and volts. */
    public static final class ClimbGains {
        public static final double S = 0.4;
        public static final double V = 1.524;
        public static final double A = 0.06096;
        public static final double P = 16.764;
        public static final double D = 0.3048;
    }

    public static final class Motion {
        public static final LinearVelocity CRUISE_VELOCITY = FeetPerSecond.of(2.0);
        public static final LinearAcceleration ACCELERATION = FeetPerSecondPerSecond.of(8.2);
        public static final Distance TOLERANCE = Inches.of(0.5);
        public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);
        public static final Time MOVE_TIMEOUT = Seconds.of(6);
        public static final LinearVelocity STALL_VELOCITY = InchesPerSecond.of(0.5);
        public static final Current JAM_CURRENT = Amps.of(90);
        public static final Time JAM_DEBOUNCE = Seconds.of(0.5);
    }

    public static final class Homing {
        public static final Voltage HOMING_VOLTAGE = Volts.of(-2.0);
        public static final Current HOMING_CURRENT = Amps.of(30);
        public static final Time HOMING_DEBOUNCE = Seconds.of(0.15);
        public static final Time HOMING_TIMEOUT = Seconds.of(4);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config SYSID_CONFIG =
                new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3), Seconds.of(6));
        public static final Distance SYSID_LIMIT_MARGIN = Inches.of(2);
    }

    public static final class Simulation {
        public static final DCMotor SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
        public static final Mass UNLOADED_MASS = Pounds.of(6);
    }
}
