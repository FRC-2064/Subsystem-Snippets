package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.ControlSender;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/** Shoulder and elbow Krakens, each with a fused CANcoder, Motion Magic with FOC. */
public class DoubleArmIOTalonFX implements DoubleArmIO {
  protected final TalonFX shoulder = new TalonFX(SHOULDER_ID, BUS);
  protected final CANcoder shoulderEncoder = new CANcoder(SHOULDER_CANCODER_ID, BUS);
  protected final TalonFX elbow = new TalonFX(ELBOW_ID, BUS);
  protected final CANcoder elbowEncoder = new CANcoder(ELBOW_CANCODER_ID, BUS);

  private final MotionMagicVoltage shoulderRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final MotionMagicVoltage elbowRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut shoulderVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final VoltageOut elbowVoltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender shoulderSender = new ControlSender(shoulder);
  private final ControlSender elbowSender = new ControlSender(elbow);
  private final double[] positionDeadbands = {
    SETPOINT_DEADBAND.in(Rotations), FEEDFORWARD_DEADBAND.in(Volts)
  };

  private final StatusSignal<Angle> shoulderPosition = shoulder.getPosition();
  private final StatusSignal<AngularVelocity> shoulderVelocity = shoulder.getVelocity();
  private final StatusSignal<Voltage> shoulderVoltage = shoulder.getMotorVoltage();
  private final StatusSignal<Current> shoulderStator = shoulder.getStatorCurrent();
  private final StatusSignal<Current> shoulderSupply = shoulder.getSupplyCurrent();
  private final StatusSignal<Temperature> shoulderTemp = shoulder.getDeviceTemp();
  private final StatusSignal<Angle> elbowPosition = elbow.getPosition();
  private final StatusSignal<AngularVelocity> elbowVelocity = elbow.getVelocity();
  private final StatusSignal<Voltage> elbowVoltage = elbow.getMotorVoltage();
  private final StatusSignal<Current> elbowStator = elbow.getStatorCurrent();
  private final StatusSignal<Current> elbowSupply = elbow.getSupplyCurrent();
  private final StatusSignal<Temperature> elbowTemp = elbow.getDeviceTemp();

  public DoubleArmIOTalonFX() {
    configureEncoder(
        shoulderEncoder, SHOULDER_CANCODER_OFFSET, SHOULDER_CANCODER_CLOCKWISE_POSITIVE);
    configureEncoder(elbowEncoder, ELBOW_CANCODER_OFFSET, ELBOW_CANCODER_CLOCKWISE_POSITIVE);
    configureMotor(
        shoulder,
        SHOULDER_INVERTED,
        SHOULDER_CANCODER_ID,
        SHOULDER_GEAR_RATIO,
        new Slot0Configs()
            .withKS(SHOULDER_KS)
            .withKV(SHOULDER_KV)
            .withKA(SHOULDER_KA)
            .withKP(SHOULDER_KP)
            .withKD(SHOULDER_KD),
        SHOULDER_CRUISE_VELOCITY,
        SHOULDER_ACCELERATION,
        SHOULDER_MIN,
        SHOULDER_MAX);
    configureMotor(
        elbow,
        ELBOW_INVERTED,
        ELBOW_CANCODER_ID,
        ELBOW_GEAR_RATIO,
        new Slot0Configs()
            .withKS(ELBOW_KS)
            .withKV(ELBOW_KV)
            .withKA(ELBOW_KA)
            .withKP(ELBOW_KP)
            .withKD(ELBOW_KD),
        ELBOW_CRUISE_VELOCITY,
        ELBOW_ACCELERATION,
        ELBOW_MIN,
        ELBOW_MAX);

    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        shoulderPosition,
        shoulderVelocity,
        shoulderVoltage,
        shoulderStator,
        shoulderSupply,
        elbowPosition,
        elbowVelocity,
        elbowVoltage,
        elbowStator,
        elbowSupply);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, shoulderTemp, elbowTemp);
    // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE,
        shoulderEncoder.getPosition(),
        shoulderEncoder.getVelocity(),
        elbowEncoder.getPosition(),
        elbowEncoder.getVelocity());
    ParentDevice.optimizeBusUtilizationForAll(shoulder, shoulderEncoder, elbow, elbowEncoder);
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

  private static void configureMotor(
      TalonFX motor,
      boolean inverted,
      int encoderId,
      double gearRatio,
      Slot0Configs gains,
      AngularVelocity cruiseVelocity,
      AngularAcceleration acceleration,
      Angle min,
      Angle max) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Feedback.FeedbackRemoteSensorID = encoderId;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.RotorToSensorRatio = gearRatio;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0 = gains;
    config.MotionMagic.MotionMagicCruiseVelocity = cruiseVelocity.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = acceleration.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = max.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = min.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);
  }

  @Override
  public void updateInputs(DoubleArmIOInputs inputs) {
    BaseStatusSignal.refreshAll(
        shoulderPosition,
        shoulderVelocity,
        shoulderVoltage,
        shoulderStator,
        shoulderSupply,
        shoulderTemp,
        elbowPosition,
        elbowVelocity,
        elbowVoltage,
        elbowStator,
        elbowSupply,
        elbowTemp);
    inputs.shoulderConnected = shoulder.isConnected();
    inputs.shoulderEncoderConnected = shoulderEncoder.isConnected();
    inputs.elbowConnected = elbow.isConnected();
    inputs.elbowEncoderConnected = elbowEncoder.isConnected();

    inputs.shoulderPosition = shoulderPosition.getValue();
    inputs.shoulderVelocity = shoulderVelocity.getValue();
    inputs.shoulderAppliedVoltage = shoulderVoltage.getValue();
    inputs.shoulderStatorCurrent = shoulderStator.getValue();
    inputs.shoulderSupplyCurrent = shoulderSupply.getValue();
    inputs.shoulderTemperature = shoulderTemp.getValue();

    inputs.elbowPosition = elbowPosition.getValue();
    inputs.elbowVelocity = elbowVelocity.getValue();
    inputs.elbowAppliedVoltage = elbowVoltage.getValue();
    inputs.elbowStatorCurrent = elbowStator.getValue();
    inputs.elbowSupplyCurrent = elbowSupply.getValue();
    inputs.elbowTemperature = elbowTemp.getValue();
  }

  @Override
  public void setShoulderPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    shoulderSender.sendIfMoved(
        shoulderRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
  }

  @Override
  public void setElbowPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    elbowSender.sendIfMoved(
        elbowRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
  }

  @Override
  public void setShoulderVoltage(Voltage voltage) {
    shoulderSender.send(shoulderVoltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void setElbowVoltage(Voltage voltage) {
    elbowSender.send(elbowVoltageRequest.withOutput(voltage), voltage.in(Volts));
  }

  @Override
  public void stop() {
    shoulderSender.send(neutralRequest);
    elbowSender.send(neutralRequest);
  }

  @Override
  public long getControlSends() {
    return shoulderSender.getSendCount() + elbowSender.getSendCount();
  }
}
