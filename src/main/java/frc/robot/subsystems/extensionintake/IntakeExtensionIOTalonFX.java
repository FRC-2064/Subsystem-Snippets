package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.*;
import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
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
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Rack-and-pinion intake slide on one Kraken, Motion Magic with FOC. The Talon's "rotations" are
 * meters of extension.
 */
public class IntakeExtensionIOTalonFX implements IntakeExtensionIO {
  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Meters)};

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

  public IntakeExtensionIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(MetersPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(MetersPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_EXTENSION.in(Meters);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_EXTENSION.in(Meters);
    PhoenixUtil.applyConfig(motor, config);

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
    inputs.position = Meters.of(position.getValueAsDouble());
    inputs.velocity = MetersPerSecond.of(velocity.getValueAsDouble());
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Distance extension) {
    double meters = extension.in(Meters);
    sender.sendIfMoved(positionRequest.withPosition(meters), positionDeadbands, meters);
  }

  @Override
  public void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    sender.send(
        voltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits),
        voltage.in(Volts),
        ignoreSoftLimits ? 1.0 : 0.0);
  }

  @Override
  public void stop() {
    sender.send(neutralRequest);
  }

  @Override
  public void resetPosition(Distance extension) {
    motor.setPosition(extension.in(Meters));
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
