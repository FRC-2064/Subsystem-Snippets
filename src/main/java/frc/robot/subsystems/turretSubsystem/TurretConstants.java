package frc.robot.subsystems.turretSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.CrtSolver;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * These values follow our 2026 REBUILT turret (Kraken X44, 32:1 reduction, 13T and 14T CANcoders on
 * an 80T drive gear). Zero faces robot forward and positive rotates counter-clockwise from above.
 * Measure offsets and tune the gains on your robot.
 */
public final class TurretConstants {
    /** How the turret finds its absolute angle at boot. Each mode sets its own travel limits. */
    public enum SensorMode {
        /** Two CANcoders on 13T and 14T gears meshed with the 80T drive gear, solved with CRT. */
        DUAL_CANCODER_CRT(Degrees.of(-10), Degrees.of(200)),
        /**
         * One CANcoder geared 1:1 with the turret and fused into the Kraken. Since it repeats every
         * full turn, travel is kept to 180 degrees.
         */
        SINGLE_CANCODER(Degrees.of(-90), Degrees.of(90));

        public final Angle min;
        public final Angle max;

        SensorMode(Angle min, Angle max) {
            this.min = min;
            this.max = max;
        }
    }

    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int MOTOR_ID = 40;
        public static final boolean MOTOR_INVERTED = false;

        // Encoder A is the 13T encoder in CRT mode, or the only encoder in single-CANcoder mode.
        public static final int ENCODER_A_ID = 41;
        // Encoder B is the 14T encoder (CRT mode only).
        public static final int ENCODER_B_ID = 42;
        public static final boolean ENCODER_A_CLOCKWISE_POSITIVE = true;
        public static final boolean ENCODER_B_CLOCKWISE_POSITIVE = true;
        public static final Angle ENCODER_A_OFFSET = Rotations.of(-0.321);
        public static final Angle ENCODER_B_OFFSET = Rotations.of(-0.044);

        public static final Current STATOR_LIMIT = Amps.of(40);
        public static final Current SUPPLY_LIMIT = Amps.of(30);
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Geometry {
        public static final SensorMode SENSOR_MODE = SensorMode.DUAL_CANCODER_CRT;
        public static final Angle MIN_ANGLE = SENSOR_MODE.min;
        public static final Angle MAX_ANGLE = SENSOR_MODE.max;

        // Motor rotations per turret rotation.
        public static final double GEAR_RATIO = 32.0;

        // CRT gearing: two different pinion sizes let us resolve more than one turret rotation.
        public static final int DRIVE_GEAR_TEETH = 80;
        public static final int ENCODER_A_TEETH = 13;
        public static final int ENCODER_B_TEETH = 14;

        // Adjacent CRT candidates are 0.071 encoder rotations apart for 13T/14T, so keep this well
        // under half of that spacing.
        public static final Angle CRT_MATCH_TOLERANCE = Rotations.of(0.025);

        // Search slightly past the soft limits so backlash or noise at a hardstop still seeds.
        public static final Angle CRT_SEARCH_MARGIN = Degrees.of(5);

        public static final CrtSolver.Config CRT_CONFIG =
                new CrtSolver.Config(
                        (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH,
                        (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH,
                        MIN_ANGLE.minus(CRT_SEARCH_MARGIN),
                        MAX_ANGLE.plus(CRT_SEARCH_MARGIN),
                        CRT_MATCH_TOLERANCE);
    }

    /** These example gains use turret rotations, seconds and volts. */
    public static final class Gains {
        // Run SysId on the turret to get S, V and A.
        public static final double S = 0.20;
        public static final double V = 3.5;
        public static final double A = 0.05;
        public static final double P = 60.0;
        public static final double D = 1.5;
    }

    public static final class Motion {
        public static final AngularVelocity CRUISE_VELOCITY = DegreesPerSecond.of(900);
        public static final AngularAcceleration ACCELERATION = DegreesPerSecondPerSecond.of(1800);
        public static final Angle TOLERANCE = Degrees.of(0.5);
        public static final Time AT_GOAL_DEBOUNCE = Seconds.of(0.05);
        public static final Time MOVE_TIMEOUT = Seconds.of(1.5);
        public static final AngularVelocity STALL_VELOCITY = DegreesPerSecond.of(2);
        public static final Current JAM_CURRENT = Amps.of(35);
        public static final Time JAM_DEBOUNCE = Seconds.of(0.4);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config SYSID_CONFIG =
                new SysIdRoutine.Config(Volts.of(0.5).per(Second), Volts.of(2), Seconds.of(6));
        public static final Angle SYSID_LIMIT_MARGIN = Degrees.of(15);
    }

    public static final class Simulation {
        public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX44Foc(1);
        public static final MomentOfInertia SIM_MOI = KilogramSquareMeters.of(0.1);
        public static final Angle SIM_STARTING_ANGLE = Degrees.zero();
    }
}
