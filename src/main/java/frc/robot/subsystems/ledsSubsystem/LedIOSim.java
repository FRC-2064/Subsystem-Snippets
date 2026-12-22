package frc.robot.subsystems.ledsSubsystem;

import static frc.robot.subsystems.ledsSubsystem.LedConstants.Palette.OFF;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.signals.RGBWColor;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Frequency;

/** We can check the selected color in AdvantageScope without plugging in an LED strip. */
public class LedIOSim implements LedIO {
    private String activeColorHex = OFF.toHexString();

    @Override
    public void updateInputs(LedIOInputs inputs) {
        inputs.connected = true;
        inputs.supplyVoltage = Volts.of(RobotController.getBatteryVoltage());
        inputs.fiveVRailVoltage = Volts.of(5.0);
        inputs.outputCurrent = Amps.of(0.4);
        inputs.temperature = Celsius.of(25.0);
        inputs.activeColorHex = activeColorHex;
    }

    @Override
    public void setSolid(RGBWColor color) {
        activeColorHex = color.toHexString();
    }

    @Override
    public void setStrobe(RGBWColor color, Frequency rate) {
        activeColorHex = color.toHexString();
    }

    @Override
    public void setFade(RGBWColor color, Frequency rate) {
        activeColorHex = color.toHexString();
    }

    @Override
    public void setLarson(RGBWColor color, int size, Frequency rate) {
        activeColorHex = color.toHexString();
    }

    @Override
    public void setRainbow(Frequency rate) {
        activeColorHex = "#RAINBOW";
    }

    @Override
    public void clear() {
        activeColorHex = OFF.toHexString();
    }
}
