package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Elevator on a leader and follower Kraken using Motion Magic with FOC.
 *
 * <p>The sensor-to-mechanism ratio makes the Talon's "rotations" equal meters of carriage travel,
 * so gains, Motion Magic limits, and soft limits are all in meters.
 */
public class ElevatorIOTalonFX implements ElevatorIO {
  protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(leader);
  private final double[] positionDeadbands = {SETPOINT_DEADBAND.in(Meters)};

  private final StatusSignal<Angle> position = leader.getPosition();
  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = leader.getDeviceTemp();

  public ElevatorIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        LEADER_INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.SensorToMechanismRatio = GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kG = KG;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(MetersPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(MetersPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_HEIGHT.in(Meters);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_HEIGHT.in(Meters);
    PhoenixUtil.applyConfig(leader, config);

    // The follower's own position is never reset, so it must not enforce soft limits.
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    PhoenixUtil.applyConfig(follower, config);

    // Sent once; Phoenix keeps re-sending it in the background.
    follower.setControl(
        new Follower(
            LEADER_ID,
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    // The follower mirrors the leader's output signals; keep them alive.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, leader.getDutyCycle(), leader.getTorqueCurrent());
    ParentDevice.optimizeBusUtilizationForAll(leader, follower);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
    inputs.leaderConnected = leader.isConnected();
    inputs.followerConnected = follower.isConnected();
    inputs.leaderReset = leader.hasResetOccurred();
    inputs.position = Meters.of(position.getValueAsDouble());
    inputs.velocity = MetersPerSecond.of(velocity.getValueAsDouble());
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();
  }

  @Override
  public void setPosition(Distance height) {
    double meters = height.in(Meters);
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
  public void resetPosition(Distance height) {
    leader.setPosition(height.in(Meters));
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
