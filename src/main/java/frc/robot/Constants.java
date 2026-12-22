package frc.robot;

import static org.wpilib.units.Units.Milliseconds;

import com.ctre.phoenix6.CANBus;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Time;

/**
 * All of our mechanisms use the same loop period and CAN buses. Keep the rest of their constants in
 * the package we copy.
 */
public final class Constants {

    /** Execution mode of the robot project. */
    public enum Mode {
        /** Running on a physical robot. */
        REAL,

        /** Running a physics simulation. */
        SIM,

        /** Replaying from an AdvantageKit log file. */
        REPLAY
    }

    /** Mode used when not on a real robot. Change to {@link Mode#REPLAY} to replay a log. */
    public static final Mode SIM_MODE = Mode.SIM;

    /** Current robot execution mode. */
    public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

    /** Main loop period. Physics sims step by this amount each loop. */
    public static final Time LOOP_PERIOD = Milliseconds.of(20);

    /** The field this robot plays on (AprilTag poses, length, width). */
    public static final Field FIELD = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

    /**
     * CAN buses.
     *
     * <p>Phoenix simulation puts every bus on one simulated bus, so device IDs must be unique per
     * device type across all buses or simulated devices collide. The snippets avoid the 2026 swerve
     * IDs on "Comp" (Talons 12–15 and 22–25, CANcoders 2–5, Pigeon 60).
     */
    public static final class CAN {

        /** Systemcore built-in CAN port 0. */
        public static final CANBus SYSTEMCORE = new CANBus(CANPort.CAN_S0);

        /** CANivore, by name. */
        public static final CANBus CANIVORE = new CANBus("canivore");
    }
}
