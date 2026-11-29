package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Spindexer and kicker Krakens, VoltageOut with FOC. */
public class IndexerIOTalonFX implements IndexerIO {
  protected final TalonFX spindexer = new TalonFX(SPINDEXER_ID, BUS);
  protected final TalonFX kickerLeader = new TalonFX(KICKER_LEADER_ID, BUS);
  protected final TalonFX kickerFollower = new TalonFX(KICKER_FOLLOWER_ID, BUS);

  private final VoltageOut spindexerRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut kickerRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> spindexerPosition = spindexer.getPosition();
  private final StatusSignal<AngularVelocity> spindexerVelocity = spindexer.getVelocity();
  private final StatusSignal<Voltage> spindexerVoltage = spindexer.getMotorVoltage();
  private final StatusSignal<Current> spindexerStator = spindexer.getStatorCurrent();
  private final StatusSignal<Temperature> spindexerTemp = spindexer.getDeviceTemp();
  private final StatusSignal<Angle> kickerPosition = kickerLeader.getPosition();
  private final StatusSignal<AngularVelocity> kickerVelocity = kickerLeader.getVelocity();
  private final StatusSignal<Voltage> kickerVoltage = kickerLeader.getMotorVoltage();
  private final StatusSignal<Current> kickerStator = kickerLeader.getStatorCurrent();
  private final StatusSignal<Temperature> kickerTemp = kickerLeader.getDeviceTemp();

  public IndexerIOTalonFX() {
    PhoenixUtil.applyConfig(spindexer, config(SPINDEXER_INVERTED, SPINDEXER_GEAR_RATIO));
    var kickerConfig = config(KICKER_INVERTED, KICKER_GEAR_RATIO);
    PhoenixUtil.applyConfig(kickerLeader, kickerConfig);
    PhoenixUtil.applyConfig(kickerFollower, kickerConfig);
    kickerFollower.setControl(
        new Follower(
            KICKER_LEADER_ID,
            KICKER_FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        spindexerPosition,
        spindexerVelocity,
        spindexerVoltage,
        spindexerStator,
        kickerPosition,
        kickerVelocity,
        kickerVoltage,
        kickerStator,
        kickerLeader.getDutyCycle(),
        kickerLeader.getTorqueCurrent());
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, spindexerTemp, kickerTemp);
    ParentDevice.optimizeBusUtilizationForAll(spindexer, kickerLeader, kickerFollower);
  }

  private static TalonFXConfiguration config(boolean inverted, double gearRatio) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.Feedback.SensorToMechanismRatio = gearRatio;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        spindexerPosition,
        spindexerVelocity,
        spindexerVoltage,
        spindexerStator,
        spindexerTemp,
        kickerPosition,
        kickerVelocity,
        kickerVoltage,
        kickerStator,
        kickerTemp);
    inputs.spindexerConnected = spindexer.isConnected();
    inputs.kickerLeaderConnected = kickerLeader.isConnected();
    inputs.kickerFollowerConnected = kickerFollower.isConnected();
    inputs.spindexerPosition = spindexerPosition.getValue();
    inputs.spindexerVelocity = spindexerVelocity.getValue();
    inputs.spindexerAppliedVoltage = spindexerVoltage.getValue();
    inputs.spindexerStatorCurrent = spindexerStator.getValue();
    inputs.spindexerTemperature = spindexerTemp.getValue();
    inputs.kickerPosition = kickerPosition.getValue();
    inputs.kickerVelocity = kickerVelocity.getValue();
    inputs.kickerAppliedVoltage = kickerVoltage.getValue();
    inputs.kickerStatorCurrent = kickerStator.getValue();
    inputs.kickerTemperature = kickerTemp.getValue();
  }

  @Override
  public void setSpindexerVoltage(Voltage voltage) {
    spindexer.setControl(spindexerRequest.withOutput(voltage));
  }

  @Override
  public void setKickerVoltage(Voltage voltage) {
    kickerLeader.setControl(kickerRequest.withOutput(voltage));
  }

  @Override
  public void stop() {
    spindexer.setControl(neutralRequest);
    kickerLeader.setControl(neutralRequest);
  }
}
