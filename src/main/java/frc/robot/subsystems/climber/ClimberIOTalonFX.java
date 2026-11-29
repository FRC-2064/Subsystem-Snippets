package frc.robot.subsystems.climber;

import static frc.robot.subsystems.climber.ClimberConstants.*;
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
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.units.measure.*;

/**
 * Climber on a leader + follower Kraken X60 (FOC, brake mode) with dual Phoenix gain slots (Slot 0
 * unloaded, Slot 1 loaded climb) and an optional PWM ratchet servo.
 */
public class ClimberIOTalonFX implements ClimberIO {
  protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
  protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);
  private final PWM ratchetServo = HAS_RATCHET_SERVO ? new PWM(RATCHET_PWM_CHANNEL) : null;

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> position = leader.getPosition();
  private final StatusSignal<AngularVelocity> velocity = leader.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = leader.getDeviceTemp();

  protected boolean ratchetEngaged = true;

  public ClimberIOTalonFX() {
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

    config.Slot0.kS = UNLOADED_KS;
    config.Slot0.kV = UNLOADED_KV;
    config.Slot0.kA = UNLOADED_KA;
    config.Slot0.kP = UNLOADED_KP;
    config.Slot0.kD = UNLOADED_KD;

    config.Slot1.kS = CLIMB_KS;
    config.Slot1.kV = CLIMB_KV;
    config.Slot1.kA = CLIMB_KA;
    config.Slot1.kP = CLIMB_KP;
    config.Slot1.kD = CLIMB_KD;

    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(MetersPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(MetersPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_EXTENSION.in(Meters);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_EXTENSION.in(Meters);
    PhoenixUtil.applyConfig(leader, config);

    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    PhoenixUtil.applyConfig(follower, config);

    follower.setControl(
        new Follower(
            LEADER_ID,
            FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, leader.getDutyCycle(), leader.getTorqueCurrent());
    ParentDevice.optimizeBusUtilizationForAll(leader, follower);

    setRatchetEngaged(true);
  }

  @Override
  public void updateInputs(ClimberIOInputs inputs) {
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
    inputs.ratchetEngaged = ratchetEngaged;
  }

  @Override
  public void setPosition(Distance extension, int slot) {
    leader.setControl(positionRequest.withPosition(extension.in(Meters)).withSlot(slot));
  }

  @Override
  public void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    leader.setControl(
        voltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits));
  }

  @Override
  public void stop() {
    leader.setControl(neutralRequest);
  }

  @Override
  public void setRatchetEngaged(boolean engaged) {
    ratchetEngaged = engaged;
    if (ratchetServo != null) {
      ratchetServo.setPulseTimeMicroseconds(engaged ? RATCHET_ENGAGED_US : RATCHET_DISENGAGED_US);
    }
  }

  @Override
  public boolean resetPosition(Distance extension) {
    return PhoenixUtil.tryUntilOk(() -> leader.setPosition(extension.in(Meters))).isOK();
  }
}
