package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Gains.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Geometry.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Motion.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Motors.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * One Kraken drives the rack-and-pinion intake slide with Motion Magic. We scale the Talon's sensor
 * ratio so its mechanism units are inches of travel.
 */
public class IntakeExtensionIOTalonFX implements IntakeExtensionIO {
    protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

    private final MotionMagicVoltage positionRequest =
            new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals here and refresh them together in updateInputs().
    private final StatusSignal<Angle> position = motor.getPosition(false);
    private final StatusSignal<AngularVelocity> velocity = motor.getVelocity(false);
    private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage(false);
    private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent(false);
    private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent(false);
    private final StatusSignal<Temperature> temperature = motor.getDeviceTemp(false);

    public IntakeExtensionIOTalonFX() {
        var c = new TalonFXConfiguration();

        c.MotorOutput.withInverted(
                        MOTOR_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);

        // The Talon divides rotor rotations by this ratio. That gives us inches of travel,
        // so we can use the same units for our goals, soft limits and Motion Magic.
        c.Feedback.withSensorToMechanismRatio(ROTOR_ROTATIONS_PER_INCH);

        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);

        c.Slot0.withKS(S).withKV(V).withKA(A).withKP(P).withKD(D);

        c.MotionMagic.withMotionMagicCruiseVelocity(CRUISE_VELOCITY.in(InchesPerSecond))
                .withMotionMagicAcceleration(ACCELERATION.in(InchesPerSecondPerSecond));

        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_EXTENSION.in(Inches))
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_EXTENSION.in(Inches));
        PhoenixUtil.applyConfig(motor, c);

        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
        ParentDevice.optimizeBusUtilizationForAll(motor);
    }

    @Override
    public void updateInputs(IntakeExtensionIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
        inputs.connected = motor.isConnected();
        inputs.motorReset = motor.hasResetOccurred();
        inputs.position = Inches.of(position.getValueAsDouble());
        inputs.velocity = InchesPerSecond.of(velocity.getValueAsDouble());
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.statorCurrent = statorCurrent.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.temperature = temperature.getValue();
    }

    @Override
    public void setPosition(Distance extension) {
        motor.setControl(positionRequest.withPosition(extension.in(Inches)));
    }

    @Override
    public void setVoltage(Voltage v, boolean ignoreSoftLimits) {
        motor.setControl(voltageRequest.withOutput(v).withIgnoreSoftwareLimits(ignoreSoftLimits));
    }

    @Override
    public void stop() {
        motor.setControl(neutralRequest);
    }

    @Override
    public boolean resetPosition(Distance extension) {
        return motor.setPosition(extension.in(Inches)).isOK();
    }
}
