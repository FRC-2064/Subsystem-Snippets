package frc.robot.subsystems.leds;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.signals.RGBWColor;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/** CANdle LED hardware abstraction. Default methods are no-ops for AdvantageKit replay. */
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
