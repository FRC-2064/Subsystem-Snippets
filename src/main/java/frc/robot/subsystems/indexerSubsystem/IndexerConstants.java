package frc.robot.subsystems.indexerSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.Constants;
import frc.robot.lib.SysIdRoutine;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;

/**
 * These values follow our 2026 REBUILT spindexer and two-motor kicker setup using Krakens. Measure
 * and tune the voltages on your robot.
 */
public final class IndexerConstants {
    public static final class Motors {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int SPINDEXER_ID = 52;
        public static final int KICKER_LEADER_ID = 53;
        public static final int KICKER_FOLLOWER_ID = 54;
        public static final boolean SPINDEXER_INVERTED = true;
        public static final boolean KICKER_INVERTED = true;
        public static final boolean KICKER_FOLLOWER_OPPOSED = false;
        public static final Current STATOR_LIMIT = Amps.of(35);
        public static final Current SUPPLY_LIMIT = Amps.of(30);
        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4);
    }

    public static final class Geometry {
        public static final double SPINDEXER_GEAR_RATIO = 10.0;
        public static final double KICKER_GEAR_RATIO = 1.0;
    }

    public static final class Operation {
        public static final Voltage SPINDEXER_FEED_VOLTAGE = Volts.of(3.0);
        public static final Voltage KICKER_FEED_VOLTAGE = Volts.of(4.2);
        public static final Voltage SPINDEXER_EJECT_VOLTAGE = Volts.of(-3.0);
        public static final Voltage KICKER_EJECT_VOLTAGE = Volts.of(-3.0);

        // After we stop feeding, reverse the kicker briefly so a game piece is not left wedged
        // against the spinning flywheel.
        public static final Voltage KICKER_CLEAR_VOLTAGE = Volts.of(-3.0);
        public static final Time CLEAR_TIME = Seconds.of(0.25);
    }

    public static final class SysId {
        public static final SysIdRoutine.Config SYSID_CONFIG =
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(6), Seconds.of(8));
    }

    public static final class Simulation {
        public static final DCMotor SPINDEXER_SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
        public static final DCMotor KICKER_SIM_MOTORS = DCMotor.getKrakenX60Foc(2);
        public static final MomentOfInertia SPINDEXER_SIM_MOI = KilogramSquareMeters.of(0.02);
        public static final MomentOfInertia KICKER_SIM_MOI = KilogramSquareMeters.of(0.001);
    }
}
