package frc.robot.subsystems.ledsSubsystem;

import static frc.robot.subsystems.ledsSubsystem.LedConstants.Animation.*;
import static frc.robot.subsystems.ledsSubsystem.LedConstants.Palette.*;
import static frc.robot.subsystems.ledsSubsystem.LedConstants.Strip.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SingleFadeAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/** The CANdle keeps running an animation until we replace it or clear its slot. */
public class LedIOCANdle implements LedIO {
    private final CANdle candle = new CANdle(CAN_ID, BUS);

    private final EmptyAnimation emptyAnimation = new EmptyAnimation(ANIMATION_SLOT);
    private final SolidColor solidRequest = new SolidColor(START_INDEX, END_INDEX);
    private final StrobeAnimation strobeRequest =
            new StrobeAnimation(START_INDEX, END_INDEX).withSlot(ANIMATION_SLOT);
    private final SingleFadeAnimation fadeRequest =
            new SingleFadeAnimation(START_INDEX, END_INDEX).withSlot(ANIMATION_SLOT);
    private final LarsonAnimation larsonRequest =
            new LarsonAnimation(START_INDEX, END_INDEX)
                    .withSlot(ANIMATION_SLOT)
                    .withBounceMode(LarsonBounceValue.Front);
    private final RainbowAnimation rainbowRequest =
            new RainbowAnimation(START_INDEX, END_INDEX)
                    .withSlot(ANIMATION_SLOT)
                    .withBrightness(BRIGHTNESS);

    private final StatusSignal<Voltage> supplyVoltage = candle.getSupplyVoltage(false);
    private final StatusSignal<Voltage> fiveVRailVoltage = candle.getFiveVRailVoltage(false);
    private final StatusSignal<Current> outputCurrent = candle.getOutputCurrent(false);
    private final StatusSignal<Temperature> temperature = candle.getDeviceTemp(false);

    private String activeColorHex = OFF.toHexString();

    public LedIOCANdle() {
        var c = new CANdleConfiguration();
        c.LED.withStripType(STRIP_TYPE)
                .withBrightnessScalar(BRIGHTNESS)
                .withLossOfSignalBehavior(LOSS_OF_SIGNAL);
        PhoenixUtil.applyConfig(candle, c);

        BaseStatusSignal.setUpdateFrequencyForAll(
                SLOW_SIGNAL_RATE, supplyVoltage, fiveVRailVoltage, outputCurrent, temperature);
        ParentDevice.optimizeBusUtilizationForAll(candle);

        clear();
    }

    @Override
    public void updateInputs(LedIOInputs inputs) {
        BaseStatusSignal.refreshAll(supplyVoltage, fiveVRailVoltage, outputCurrent, temperature);
        inputs.connected = candle.isConnected();
        inputs.supplyVoltage = supplyVoltage.getValue();
        inputs.fiveVRailVoltage = fiveVRailVoltage.getValue();
        inputs.outputCurrent = outputCurrent.getValue();
        inputs.temperature = temperature.getValue();
        inputs.activeColorHex = activeColorHex;
    }

    @Override
    public void setSolid(RGBWColor color) {
        candle.setControl(emptyAnimation);
        candle.setControl(solidRequest.withColor(color));
        activeColorHex = color.toHexString();
    }

    @Override
    public void setStrobe(RGBWColor color, Frequency rate) {
        candle.setControl(strobeRequest.withColor(color).withFrameRate(rate));
        activeColorHex = color.toHexString();
    }

    @Override
    public void setFade(RGBWColor color, Frequency rate) {
        candle.setControl(fadeRequest.withColor(color).withFrameRate(rate));
        activeColorHex = color.toHexString();
    }

    @Override
    public void setLarson(RGBWColor color, int size, Frequency rate) {
        candle.setControl(larsonRequest.withColor(color).withSize(size).withFrameRate(rate));
        activeColorHex = color.toHexString();
    }

    @Override
    public void setRainbow(Frequency rate) {
        candle.setControl(rainbowRequest.withFrameRate(rate));
        activeColorHex = "#RAINBOW";
    }

    @Override
    public void clear() {
        setSolid(OFF);
    }
}
