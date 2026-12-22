package frc.robot.subsystems.canRangeSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.UpdateModeValue;
import frc.robot.Constants;
import org.wpilib.units.measure.*;

/**
 * Measure across the chute with and without a piece. Pick a threshold between those two readings.
 */
public final class CanRangeConstants {

    public static final class Sensor {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int CAN_ID = 57;

        public static final UpdateModeValue UPDATE_MODE = UpdateModeValue.ShortRange100Hz;
    }

    public static final class Detection {
        /** Hardware proximity threshold and hysteresis (built into CANrange firmware). */
        public static final Distance PROXIMITY_THRESHOLD = Inches.of(4.0);

        public static final Distance PROXIMITY_HYSTERESIS = Inches.of(0.5);

        /**
         * Minimum return signal strength required to treat a reading as valid (filters ambient
         * noise).
         */
        public static final double MIN_SIGNAL_STRENGTH = 2500.0;

        /**
         * Narrow FOV cone so the sensor looks straight across the chute and ignores nearby walls.
         */
        public static final Angle FOV_CENTER_X = Degrees.of(0.0);

        public static final Angle FOV_CENTER_Y = Degrees.of(0.0);
        public static final Angle FOV_RANGE_X = Degrees.of(6.75);
        public static final Angle FOV_RANGE_Y = Degrees.of(6.75);

        /** Software debounce on top of hardware hysteresis to ignore brief game-piece bounce. */
        public static final Time DETECT_DEBOUNCE = Milliseconds.of(40.0);

        public static final Frequency FAST_SIGNAL_RATE = Hertz.of(100.0);
        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(10.0);
    }

    public static final class Simulation {
        /** Default unobstructed distance reported in simulation when no game piece is present. */
        public static final Distance SIM_EMPTY_DISTANCE = Feet.of(3);

        public static final Distance SIM_PIECE_DISTANCE = Inches.of(2);
    }
}
