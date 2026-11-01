package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.*;
import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Intake rollers on one Kraken, voltage control with FOC. */
public class IntakeRollersIOTalonFX implements IntakeRollersIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);

  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

  public IntakeRollersIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    PhoenixUtil.applyConfig(motor, config);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    ParentDevice.optimizeBusUtilizationForAll(motor);
  }

  @Override
  public void updateInputs(IntakeRollersIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.connected = motor.isConnected();
    inputs.velocity = velocity.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setVoltage(Voltage voltage) {
    sender.send(voltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
