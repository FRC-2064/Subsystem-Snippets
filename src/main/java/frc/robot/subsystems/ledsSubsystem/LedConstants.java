package frc.robot.subsystems.ledsSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.LossOfSignalBehaviorValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;
import frc.robot.Constants;
import org.wpilib.units.measure.Frequency;

/** The CANdle has eight LEDs on the board. Our first LED on the strip is number 8. */
public final class LedConstants {

    public static final class Strip {
        public static final CANBus BUS = Constants.CAN.CANIVORE;
        public static final int CAN_ID = 58;

        public static final StripTypeValue STRIP_TYPE = StripTypeValue.GRB;
        public static final double BRIGHTNESS = 0.7;
        public static final LossOfSignalBehaviorValue LOSS_OF_SIGNAL =
                LossOfSignalBehaviorValue.DisableLEDs;

        /** Inclusive LED index range driven by {@link Leds} (0–7 onboard + 60 external LEDs). */
        public static final int START_INDEX = 0;

        public static final int END_INDEX = 67;
    }

    public static final class Animation {
        public static final int ANIMATION_SLOT = 0;
        public static final int LARSON_SIZE = 6;

        public static final Frequency SLOW_SIGNAL_RATE = Hertz.of(4.0);
        public static final Frequency FAST_STROBE_RATE = Hertz.of(10.0);
        public static final Frequency SLOW_STROBE_RATE = Hertz.of(4.0);
        public static final Frequency FADE_RATE = Hertz.of(30.0);
        public static final Frequency LARSON_RATE = Hertz.of(40.0);
        public static final Frequency RAINBOW_RATE = Hertz.of(50.0);
    }

    public static final class Palette {
        public static final RGBWColor OFF = new RGBWColor(0, 0, 0);
        public static final RGBWColor RED = new RGBWColor(255, 0, 0);
        public static final RGBWColor BLUE = new RGBWColor(0, 60, 255);
        public static final RGBWColor GREEN = new RGBWColor(0, 255, 40);
        public static final RGBWColor GOLD = new RGBWColor(255, 180, 0);
        public static final RGBWColor ORANGE = new RGBWColor(255, 70, 0);
        public static final RGBWColor PURPLE = new RGBWColor(160, 0, 255);
        public static final RGBWColor CYAN = new RGBWColor(0, 220, 255);
        public static final RGBWColor WHITE = new RGBWColor(255, 255, 255);
    }
}
