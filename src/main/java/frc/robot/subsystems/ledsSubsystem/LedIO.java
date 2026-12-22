package frc.robot.subsystems.ledsSubsystem;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.signals.RGBWColor;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** A pattern tells the strip what to do. The inputs tell us what was running last loop. */
public interface LedIO {
    @AutoLog
    class LedIOInputs {
        public boolean connected = false;
        public Voltage supplyVoltage = Volts.zero();
        public Voltage fiveVRailVoltage = Volts.zero();
        public Current outputCurrent = Amps.zero();
        public Temperature temperature = Celsius.zero();
        public String activeColorHex = "#000000";
    }

    default void updateInputs(LedIOInputs inputs) {}

    default void setSolid(RGBWColor color) {}

    default void setStrobe(RGBWColor color, Frequency rate) {}

    default void setFade(RGBWColor color, Frequency rate) {}

    default void setLarson(RGBWColor color, int size, Frequency rate) {}

    default void setRainbow(Frequency rate) {}

    default void clear() {}
}
