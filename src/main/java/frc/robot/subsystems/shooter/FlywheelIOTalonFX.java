package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;
import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Flywheel on a leader and follower Kraken, VelocityVoltage with FOC. */
public class FlywheelIOTalonFX implements FlywheelIO {
  protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(leader);
  private final double[] velocityDeadbands = {SETPOINT_DEADBAND.in(RotationsPerSecond)};

  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = leader.getDeviceTemp();

  public FlywheelIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        LEADER_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    PhoenixUtil.applyConfig(leader, config);
    PhoenixUtil.applyConfig(follower, config);

    // Sent once; Phoenix keeps re-sending it in the background.
    follower.setControl(
        new Follower(
            LEADER_ID,
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, leader.getDutyCycle(), leader.getTorqueCurrent());
    ParentDevice.optimizeBusUtilizationForAll(leader, follower);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.leaderConnected = leader.isConnected();
    inputs.followerConnected = follower.isConnected();
    inputs.velocity = velocity.getValue();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setVelocity(AngularVelocity target) {
    double rps = target.in(RotationsPerSecond);
    sender.sendIfMoved(velocityRequest.withVelocity(rps), velocityDeadbands, rps);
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
