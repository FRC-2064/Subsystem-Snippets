package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Rollers.Motors.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * One Kraken spins the extension intake rollers on open-loop voltage. We use coast mode so game
 * pieces don't get pinched when the rollers stop.
 */
public class IntakeRollersIOTalonFX implements IntakeRollersIO {
    protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals here and refresh them together in updateInputs().
    private final StatusSignal<Angle> position = motor.getPosition(false);
    private final StatusSignal<AngularVelocity> velocity = motor.getVelocity(false);
    private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage(false);
    private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent(false);
    private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent(false);
    private final StatusSignal<Temperature> temperature = motor.getDeviceTemp(false);

    public IntakeRollersIOTalonFX() {
        var c = new TalonFXConfiguration();

        c.MotorOutput.withInverted(
                        MOTOR_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast);

        c.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);
        PhoenixUtil.applyConfig(motor, c);

        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
        ParentDevice.optimizeBusUtilizationForAll(motor);
    }

    @Override
    public void updateInputs(IntakeRollersIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
        inputs.connected = motor.isConnected();
        inputs.position = position.getValue();
        inputs.velocity = velocity.getValue();
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.statorCurrent = statorCurrent.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.temperature = temperature.getValue();
    }

    @Override
    public void setVoltage(Voltage v) {
        motor.setControl(voltageRequest.withOutput(v));
    }

    @Override
    public void stop() {
        motor.setControl(neutralRequest);
    }
}
