package frc.robot.subsystems.pivotElevatorSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * Measure the moving parts in CAD. How far the carriage is from the pivot matters just as much as
 * how heavy it is.
 */
public final class PivotElevatorConstants {
    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int PIVOT_LEADER_ID = 45;
        public static final int PIVOT_FOLLOWER_ID = 46;
        public static final int PIVOT_CANCODER_ID = 47;
        public static final int TELESCOPE_LEADER_ID = 48;
        public static final int TELESCOPE_FOLLOWER_ID = 49;
        public static final int WRIST_ID = 50;
        public static final int WRIST_CANCODER_ID = 51;

        public static final boolean PIVOT_INVERTED = false;
        public static final boolean PIVOT_FOLLOWER_OPPOSED = true;
        public static final boolean PIVOT_CANCODER_CLOCKWISE_POSITIVE = false;

        /** Set so the pivot CANcoder reads 0 with the telescope level. */
        public static final Angle PIVOT_CANCODER_OFFSET = Rotations.of(0.0);

        public static final boolean TELESCOPE_INVERTED = false;
        public static final boolean TELESCOPE_FOLLOWER_OPPOSED = true;

        public static final boolean WRIST_INVERTED = false;
        public static final boolean WRIST_CANCODER_CLOCKWISE_POSITIVE = false;

        /** Set so the wrist CANcoder reads 0 with the end effector in line with the telescope. */
        public static final Angle WRIST_CANCODER_OFFSET = Rotations.of(0.0);

        public static final DCMotor PIVOT_MOTORS = DCMotor.getKrakenX60Foc(2);
        public static final DCMotor TELESCOPE_MOTORS = DCMotor.getKrakenX60Foc(2);
        public static final DCMotor WRIST_MOTOR = DCMotor.getKrakenX44Foc(1);

        public static final Current PIVOT_STATOR_LIMIT = Amps.of(80);
        public static final Current TELESCOPE_STATOR_LIMIT = Amps.of(80);
        public static final Current WRIST_STATOR_LIMIT = Amps.of(40);
        public static final Current SUPPLY_LIMIT = Amps.of(50);

        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Geometry {
        /** Motor rotations per pivot rotation. */
        public static final double PIVOT_GEAR_RATIO = 120.0;

        /** Motor rotations per telescope pulley rotation. */
        public static final double TELESCOPE_GEAR_RATIO = 5.0;

        // Each tooth moves the belt one pitch. Here the carriage moves 1:1 with the belt
        // (multiply by the stage count if you rig it as a cascade).
        public static final Distance TELESCOPE_BELT_PITCH = Millimeters.of(5);
        public static final int TELESCOPE_PULLEY_TEETH = 24;
        public static final Distance TELESCOPE_TRAVEL_PER_REVOLUTION =
                TELESCOPE_BELT_PITCH.times(TELESCOPE_PULLEY_TEETH);
        public static final double TELESCOPE_ROTOR_ROTATIONS_PER_FOOT =
                TELESCOPE_GEAR_RATIO / TELESCOPE_TRAVEL_PER_REVOLUTION.in(Feet);

        /** Motor rotations per wrist rotation. */
        public static final double WRIST_GEAR_RATIO = 40.0;

        public static final Angle PIVOT_MIN = Degrees.of(-5);
        public static final Angle PIVOT_MAX = Degrees.of(100);
        public static final Distance MIN_EXTENSION = Feet.zero();
        public static final Distance MAX_EXTENSION = Inches.of(50);
        public static final Angle WRIST_MIN = Degrees.of(-120);
        public static final Angle WRIST_MAX = Degrees.of(120);

        /** Pivot axis to wrist axis with the telescope fully retracted. */
        public static final Distance RETRACTED_LENGTH = Inches.of(30);

        /** Highest the wrist axis may go above the pivot axis. */
        public static final Distance MAX_HEIGHT = Inches.of(80);

        /** Farthest the wrist axis may go in front of or behind the pivot axis. */
        public static final Distance MAX_REACH = Inches.of(46);

        // Masses and centers of mass for gravity feedforward and simulation.
        /** Fixed outer stage that only rotates with the pivot. */
        public static final Mass BASE_MASS = Pounds.of(6);

        public static final Distance BASE_COM = Inches.of(15);

        /** Fixed outer stage moment of inertia about the pivot axis. */
        public static final MomentOfInertia BASE_MOI = KilogramSquareMeters.of(0.4);

        /** Moving telescope stage; its CoM shifts outward as we extend. */
        public static final Mass CARRIAGE_MASS = Pounds.of(5);

        public static final Distance CARRIAGE_COM = Inches.of(20);

        /** Wrist plus end effector. */
        public static final Mass WRIST_MASS = Pounds.of(8);

        /** Wrist axis to wrist + end effector CoM. */
        public static final Distance WRIST_COM = Inches.of(6);

        /** Wrist plus end effector moment of inertia about its own center of mass. */
        public static final MomentOfInertia WRIST_MOI = KilogramSquareMeters.of(0.05);
    }

    /**
     * Pivot and wrist gains use rotations, seconds and volts. Telescope gains use feet, seconds and
     * volts. We leave G at zero on the Talons because gravity depends on pivot angle, extension and
     * wrist angle, so PivotElevatorDynamics computes it every loop. We leave I at zero and verify
     * the gravity model before adding integral control.
     */
    public static final class Gains {
        public static final class Pivot {
            public static final double S = 0.20;
            public static final double V = 14.0;
            public static final double A = 0.30;
            public static final double P = 90.0;
            public static final double D = 4.0;
        }

        public static final class Telescope {
            public static final double S = 0.15;
            public static final double V = 1.524;
            public static final double A = 0.03048;
            public static final double P = 12.192;
            public static final double D = 0.3048;
        }

        public static final class Wrist {
            public static final double S = 0.10;
            public static final double V = 3.8;
            public static final double A = 0.05;
            public static final double P = 60.0;
            public static final double D = 1.5;
        }
    }

    public static final class Motion {
        public static final AngularVelocity PIVOT_CRUISE_VELOCITY = RotationsPerSecond.of(0.4);
        public static final AngularAcceleration PIVOT_ACCELERATION =
                RotationsPerSecondPerSecond.of(1.2);
        public static final LinearVelocity TELESCOPE_CRUISE_VELOCITY = FeetPerSecond.of(6.56);
        public static final LinearAcceleration TELESCOPE_ACCELERATION =
                FeetPerSecondPerSecond.of(26.25);
        public static final AngularVelocity WRIST_CRUISE_VELOCITY = RotationsPerSecond.of(1.5);
        public static final AngularAcceleration WRIST_ACCELERATION =
                RotationsPerSecondPerSecond.of(5.0);

        /**
         * Pivot moves larger than this retract the telescope and tuck the wrist before swinging.
         */
        public static final Angle SWING_THRESHOLD = Degrees.of(25);

        /** Extension used while swinging across a large pivot move. */
        public static final Distance SAFE_EXTENSION = Inches.of(2);

        /** Wrist angle used while swinging so the end effector stays tucked in. */
        public static final Angle WRIST_TUCK = Degrees.zero();

        public static final Angle PIVOT_TOLERANCE = Degrees.of(1.5);
        public static final Distance TELESCOPE_TOLERANCE = Inches.of(0.5);
        public static final Angle WRIST_TOLERANCE = Degrees.of(2.0);
        public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.1);

        /** Longest a single motion sub-state may take before declaring a jam. */
        public static final Time MOVE_TIMEOUT = Seconds.of(3);

        public static final AngularVelocity PIVOT_STALL_VELOCITY = DegreesPerSecond.of(2.0);
        public static final LinearVelocity TELESCOPE_STALL_VELOCITY = InchesPerSecond.of(0.5);
        public static final AngularVelocity WRIST_STALL_VELOCITY = DegreesPerSecond.of(3.0);
        public static final Current PIVOT_JAM_CURRENT = Amps.of(70);
        public static final Current TELESCOPE_JAM_CURRENT = Amps.of(70);
        public static final Current WRIST_JAM_CURRENT = Amps.of(35);
        public static final Time JAM_DEBOUNCE = Seconds.of(0.5);
    }

    public static final class Homing {
        public static final Voltage HOMING_VOLTAGE = Volts.of(-1.5);
        public static final Current HOMING_CURRENT = Amps.of(25);
        public static final Time HOMING_DEBOUNCE = Seconds.of(0.25);
        public static final Time HOMING_TIMEOUT = Seconds.of(4);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config PIVOT_SYSID =
                new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(3), Seconds.of(10));
        public static final SysIdRoutine.Config TELESCOPE_SYSID =
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(4), Seconds.of(8));
        public static final SysIdRoutine.Config WRIST_SYSID =
                new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2), Seconds.of(8));
        public static final Angle PIVOT_SYSID_MARGIN = Degrees.of(10);
        public static final Distance TELESCOPE_SYSID_MARGIN = Inches.of(4);
        public static final Angle WRIST_SYSID_MARGIN = Degrees.of(15);
    }

    public static final class Simulation {
        // Estimated rotor inertia per motor so the light telescope doesn't respond faster than a
        // 20 ms sim step (not published by WCP; ~0.2 kg at 2 cm radius for X60, half for X44).
        public static final MomentOfInertia KRAKEN_X60_ROTOR_MOI = KilogramSquareMeters.of(4.0e-5);
        public static final MomentOfInertia KRAKEN_X44_ROTOR_MOI = KilogramSquareMeters.of(2.0e-5);
        public static final Angle SIM_STARTING_PIVOT = Degrees.of(85);
        public static final Angle SIM_STARTING_WRIST = Degrees.zero();
    }
}
