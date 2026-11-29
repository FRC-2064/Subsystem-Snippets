package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Pivoting elevator hardware: pivot (2 Krakens + fused CANcoder), telescope (2 Krakens, Talon units
 * are meters of extension), wrist (Kraken X44 + fused CANcoder). Motion Magic with FOC and gravity
 * feedforward from {@link PivotElevatorDynamics}.
 */
public class PivotElevatorIOTalonFX implements PivotElevatorIO {
  protected final TalonFX pivotLeader = new TalonFX(PIVOT_LEADER_ID, BUS);
  protected final TalonFX pivotFollower = new TalonFX(PIVOT_FOLLOWER_ID, BUS);
  protected final CANcoder pivotEncoder = new CANcoder(PIVOT_CANCODER_ID, BUS);
  protected final TalonFX telescopeLeader = new TalonFX(TELESCOPE_LEADER_ID, BUS);
  protected final TalonFX telescopeFollower = new TalonFX(TELESCOPE_FOLLOWER_ID, BUS);
  protected final TalonFX wrist = new TalonFX(WRIST_ID, BUS);
  protected final CANcoder wristEncoder = new CANcoder(WRIST_CANCODER_ID, BUS);

  private final MotionMagicVoltage pivotRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage telescopeRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage wristRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut pivotVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut telescopeVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut wristVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> pivotPosition = pivotLeader.getPosition();
  private final StatusSignal<AngularVelocity> pivotVelocity = pivotLeader.getVelocity();
  private final StatusSignal<Voltage> pivotVoltage = pivotLeader.getMotorVoltage();
  private final StatusSignal<Current> pivotStator = pivotLeader.getStatorCurrent();
  private final StatusSignal<Temperature> pivotTemp = pivotLeader.getDeviceTemp();
  private final StatusSignal<Angle> telescopePosition = telescopeLeader.getPosition();
  private final StatusSignal<AngularVelocity> telescopeVelocity = telescopeLeader.getVelocity();
  private final StatusSignal<Voltage> telescopeVoltage = telescopeLeader.getMotorVoltage();
  private final StatusSignal<Current> telescopeStator = telescopeLeader.getStatorCurrent();
  private final StatusSignal<Temperature> telescopeTemp = telescopeLeader.getDeviceTemp();
  private final StatusSignal<Angle> wristPosition = wrist.getPosition();
  private final StatusSignal<AngularVelocity> wristVelocity = wrist.getVelocity();
  private final StatusSignal<Voltage> wristVoltage = wrist.getMotorVoltage();
  private final StatusSignal<Current> wristStator = wrist.getStatorCurrent();
  private final StatusSignal<Temperature> wristTemp = wrist.getDeviceTemp();

  public PivotElevatorIOTalonFX() {
    configureEncoder(pivotEncoder, PIVOT_CANCODER_OFFSET, PIVOT_CANCODER_CLOCKWISE_POSITIVE);
    configureEncoder(wristEncoder, WRIST_CANCODER_OFFSET, WRIST_CANCODER_CLOCKWISE_POSITIVE);

    var pivotConfig = baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT);
    pivotConfig.Feedback.FeedbackRemoteSensorID = PIVOT_CANCODER_ID;
    pivotConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    pivotConfig.Feedback.RotorToSensorRatio = PIVOT_GEAR_RATIO;
    pivotConfig.Feedback.SensorToMechanismRatio = 1.0;
    pivotConfig.Slot0.kS = PIVOT_KS;
    pivotConfig.Slot0.kV = PIVOT_KV;
    pivotConfig.Slot0.kA = PIVOT_KA;
    pivotConfig.Slot0.kP = PIVOT_KP;
    pivotConfig.Slot0.kD = PIVOT_KD;
    pivotConfig.MotionMagic.MotionMagicCruiseVelocity =
        PIVOT_CRUISE_VELOCITY.in(RotationsPerSecond);
    pivotConfig.MotionMagic.MotionMagicAcceleration =
        PIVOT_ACCELERATION.in(RotationsPerSecondPerSecond);
    softLimits(pivotConfig, PIVOT_MIN.in(Rotations), PIVOT_MAX.in(Rotations));
    PhoenixUtil.applyConfig(pivotLeader, pivotConfig);

    var telescopeConfig = baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT);
    telescopeConfig.Feedback.SensorToMechanismRatio =
        TELESCOPE_GEAR_RATIO / TELESCOPE_DISTANCE_PER_ROTATION.in(Meters);
    telescopeConfig.Slot0.kS = TELESCOPE_KS;
    telescopeConfig.Slot0.kV = TELESCOPE_KV;
    telescopeConfig.Slot0.kA = TELESCOPE_KA;
    telescopeConfig.Slot0.kP = TELESCOPE_KP;
    telescopeConfig.Slot0.kD = TELESCOPE_KD;
    telescopeConfig.MotionMagic.MotionMagicCruiseVelocity =
        TELESCOPE_CRUISE_VELOCITY.in(MetersPerSecond);
    telescopeConfig.MotionMagic.MotionMagicAcceleration =
        TELESCOPE_ACCELERATION.in(MetersPerSecondPerSecond);
    softLimits(telescopeConfig, 0.0, MAX_EXTENSION.in(Meters));
    PhoenixUtil.applyConfig(telescopeLeader, telescopeConfig);

    var wristConfig = baseConfig(WRIST_INVERTED, WRIST_STATOR_LIMIT);
    wristConfig.Feedback.FeedbackRemoteSensorID = WRIST_CANCODER_ID;
    wristConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    wristConfig.Feedback.RotorToSensorRatio = WRIST_GEAR_RATIO;
    wristConfig.Feedback.SensorToMechanismRatio = 1.0;
    wristConfig.Slot0.kS = WRIST_KS;
    wristConfig.Slot0.kV = WRIST_KV;
    wristConfig.Slot0.kA = WRIST_KA;
    wristConfig.Slot0.kP = WRIST_KP;
    wristConfig.Slot0.kD = WRIST_KD;
    wristConfig.MotionMagic.MotionMagicCruiseVelocity =
        WRIST_CRUISE_VELOCITY.in(RotationsPerSecond);
    wristConfig.MotionMagic.MotionMagicAcceleration =
        WRIST_ACCELERATION.in(RotationsPerSecondPerSecond);
    softLimits(wristConfig, WRIST_MIN.in(Rotations), WRIST_MAX.in(Rotations));
    PhoenixUtil.applyConfig(wrist, wristConfig);

    // Followers only mirror their leader; they get current limits and brake mode, no soft limits.
    PhoenixUtil.applyConfig(pivotFollower, baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT));
    PhoenixUtil.applyConfig(
        telescopeFollower, baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT));
    pivotFollower.setControl(
        new Follower(
            PIVOT_LEADER_ID,
            PIVOT_FOLLOWER_OPPOSED ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    telescopeFollower.setControl(
        new Follower(
            TELESCOPE_LEADER_ID,
            TELESCOPE_FOLLOWER_OPPOSED
                ? MotorAlignmentValue.Opposed
                : MotorAlignmentValue.Aligned));

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        pivotPosition,
        pivotVelocity,
        pivotVoltage,
        pivotStator,
        telescopePosition,
        telescopeVelocity,
        telescopeVoltage,
        telescopeStator,
        wristPosition,
        wristVelocity,
        wristVoltage,
        wristStator);
    BaseStatusSignal.setUpdateFrequencyForAll(
        SLOW_SIGNAL_RATE, pivotTemp, telescopeTemp, wristTemp);
    // Followers mirror these leader signals; the fused Talons read these CANcoder frames.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        pivotLeader.getDutyCycle(),
        pivotLeader.getTorqueCurrent(),
        telescopeLeader.getDutyCycle(),
        telescopeLeader.getTorqueCurrent(),
        pivotEncoder.getPosition(),
        pivotEncoder.getVelocity(),
        wristEncoder.getPosition(),
        wristEncoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(
        pivotLeader,
        pivotFollower,
        pivotEncoder,
        telescopeLeader,
        telescopeFollower,
        wrist,
        wristEncoder);
  }

  private static TalonFXConfiguration baseConfig(boolean inverted, Current statorLimit) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.StatorCurrentLimit = statorLimit.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    return config;
  }

  private static void softLimits(TalonFXConfiguration config, double reverse, double forward) {
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forward;
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverse;
  }

  private static void configureEncoder(CANcoder encoder, Angle offset, boolean clockwisePositive) {
    var config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = offset.in(Rotations);
    config.MagnetSensor.SensorDirection =
        clockwisePositive
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.applyConfig(encoder, config);
  }

  @Override
  public void updateInputs(PivotElevatorIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        pivotPosition,
        pivotVelocity,
        pivotVoltage,
        pivotStator,
        pivotTemp,
        telescopePosition,
        telescopeVelocity,
        telescopeVoltage,
        telescopeStator,
        telescopeTemp,
        wristPosition,
        wristVelocity,
        wristVoltage,
        wristStator,
        wristTemp);
    inputs.pivotLeaderConnected = pivotLeader.isConnected();
    inputs.pivotFollowerConnected = pivotFollower.isConnected();
    inputs.pivotEncoderConnected = pivotEncoder.isConnected();
    inputs.telescopeLeaderConnected = telescopeLeader.isConnected();
    inputs.telescopeFollowerConnected = telescopeFollower.isConnected();
    inputs.wristConnected = wrist.isConnected();
    inputs.wristEncoderConnected = wristEncoder.isConnected();
    inputs.telescopeReset = telescopeLeader.hasResetOccurred();

    inputs.pivotPosition = pivotPosition.getValue();
    inputs.pivotVelocity = pivotVelocity.getValue();
    inputs.pivotAppliedVoltage = pivotVoltage.getValue();
    inputs.pivotStatorCurrent = pivotStator.getValue();
    inputs.pivotTemperature = pivotTemp.getValue();

    inputs.telescopePosition = Meters.of(telescopePosition.getValueAsDouble());
    inputs.telescopeVelocity = MetersPerSecond.of(telescopeVelocity.getValueAsDouble());
    inputs.telescopeAppliedVoltage = telescopeVoltage.getValue();
    inputs.telescopeStatorCurrent = telescopeStator.getValue();
    inputs.telescopeTemperature = telescopeTemp.getValue();

    inputs.wristPosition = wristPosition.getValue();
    inputs.wristVelocity = wristVelocity.getValue();
    inputs.wristAppliedVoltage = wristVoltage.getValue();
    inputs.wristStatorCurrent = wristStator.getValue();
    inputs.wristTemperature = wristTemp.getValue();
  }

  @Override
  public void setPivotPosition(Angle angle, Voltage feedforward) {
    pivotLeader.setControl(pivotRequest.withPosition(angle).withFeedForward(feedforward));
  }

  @Override
  public void setTelescopePosition(Distance extension, Voltage feedforward) {
    telescopeLeader.setControl(
        telescopeRequest.withPosition(extension.in(Meters)).withFeedForward(feedforward));
  }

  @Override
  public void setWristPosition(Angle angle, Voltage feedforward) {
    wrist.setControl(wristRequest.withPosition(angle).withFeedForward(feedforward));
  }

  @Override
  public void setPivotVoltage(Voltage voltage) {
    pivotLeader.setControl(pivotVoltageRequest.withOutput(voltage));
  }

  @Override
  public void setTelescopeVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    telescopeLeader.setControl(
        telescopeVoltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits));
  }

  @Override
  public void setWristVoltage(Voltage voltage) {
    wrist.setControl(wristVoltageRequest.withOutput(voltage));
  }

  @Override
  public boolean resetTelescopePosition(Distance extension) {
    return telescopeLeader.setPosition(extension.in(Meters)).isOK();
  }

  @Override
  public void stop() {
    pivotLeader.setControl(neutralRequest);
    telescopeLeader.setControl(neutralRequest);
    wrist.setControl(neutralRequest);
  }
}
