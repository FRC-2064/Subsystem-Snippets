package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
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
import frc.robot.lib.CrtSolver;
import frc.robot.lib.PhoenixUtil;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.units.measure.*;

/**
 * Turret on one Kraken, Motion Magic with FOC. In CRT mode the motor's own encoder is seeded from
 * two CANcoders; in single mode one CANcoder is fused into the Kraken.
 */
public class TurretIOTalonFX implements TurretIO {
  private static final boolean CRT = SENSOR_MODE == SensorMode.DUAL_CANCODER_CRT;

  protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
  protected final CANcoder encoderA = new CANcoder(ENCODER_A_ID, BUS);

  /** Null in single-CANcoder mode. */
  protected final CANcoder encoderB = CRT ? new CANcoder(ENCODER_B_ID, BUS) : null;

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0).withEnableFOC(true);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
  private final NeutralOut neutralRequest = new NeutralOut();
  private final ControlSender sender = new ControlSender(motor);
  private final double[] positionDeadbands = {
    SETPOINT_DEADBAND.in(Rotations), FEEDFORWARD_DEADBAND.in(Volts)
  };

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent();
  private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();
  private final StatusSignal<Angle> absoluteA = encoderA.getAbsolutePosition();
  private final StatusSignal<Angle> absoluteB = CRT ? encoderB.getAbsolutePosition() : null;
  private final List<BaseStatusSignal> signals = new ArrayList<>();

  private boolean seeded = !CRT;

  public TurretIOTalonFX() {
    configureEncoder(encoderA, ENCODER_A_OFFSET, ENCODER_A_CLOCKWISE_POSITIVE);
    if (CRT) {
      configureEncoder(encoderB, ENCODER_B_OFFSET, ENCODER_B_CLOCKWISE_POSITIVE);
    }

    var config = new TalonFXConfiguration();
    config.MotorOutput.Inverted =
        MOTOR_INVERTED ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    if (CRT) {
      config.Feedback.SensorToMechanismRatio = GEAR_RATIO;
    } else {
      config.Feedback.FeedbackRemoteSensorID = ENCODER_A_ID;
      config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
      config.Feedback.RotorToSensorRatio = GEAR_RATIO;
      config.Feedback.SensorToMechanismRatio = 1.0;
    }
    config.CurrentLimits.StatorCurrentLimit = STATOR_LIMIT.in(Amps);
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = SUPPLY_LIMIT.in(Amps);
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kS = KS;
    config.Slot0.kV = KV;
    config.Slot0.kA = KA;
    config.Slot0.kP = KP;
    config.Slot0.kD = KD;
    config.MotionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY.in(RotationsPerSecond);
    config.MotionMagic.MotionMagicAcceleration = ACCELERATION.in(RotationsPerSecondPerSecond);
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ANGLE.in(Rotations);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ANGLE.in(Rotations);
    PhoenixUtil.applyConfig(motor, config);

    signals.addAll(
        List.of(
            position,
            velocity,
            appliedVoltage,
            statorCurrent,
            supplyCurrent,
            temperature,
            absoluteA));
    if (CRT) {
      signals.add(absoluteB);
    }
    BaseStatusSignal.setUpdateFrequencyForAll(
        FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absoluteA);
    if (CRT) {
      BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, absoluteB);
      ParentDevice.optimizeBusUtilizationForAll(motor, encoderA, encoderB);
    } else {
      // The fused Talon reads these CANcoder frames; keep them alive through bus optimization.
      BaseStatusSignal.setUpdateFrequencyForAll(
          FAST_SIGNAL_RATE, encoderA.getPosition(), encoderA.getVelocity());
      ParentDevice.optimizeBusUtilizationForAll(motor, encoderA);
    }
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
  public void updateInputs(TurretIOInputs inputs) {
    BaseStatusSignal.refreshAll(signals);
    inputs.motorConnected = motor.isConnected();
    inputs.encoderAConnected = encoderA.isConnected();
    inputs.encoderBConnected = !CRT || encoderB.isConnected();
    // Reported before seeding so the position read this loop is never mistaken for absolute.
    inputs.seeded = seeded;
    inputs.position = position.getValue();
    inputs.velocity = velocity.getValue();
    inputs.encoderAAbsolute = absoluteA.getValue();
    inputs.encoderBAbsolute = CRT ? absoluteB.getValue() : Rotations.zero();
    inputs.appliedVoltage = appliedVoltage.getValue();
    inputs.statorCurrent = statorCurrent.getValue();
    inputs.supplyCurrent = supplyCurrent.getValue();
    inputs.temperature = temperature.getValue();

    if (!seeded) {
      trySeed();
    }
  }

  private void trySeed() {
    if (!BaseStatusSignal.isAllGood(absoluteA, absoluteB)) {
      return;
    }
    CrtSolver.solve(CRT_CONFIG, absoluteA.getValue(), absoluteB.getValue())
        .ifPresent(
            angle -> {
              motor.setPosition(angle);
              seeded = true;
            });
  }

  @Override
  public void setPosition(Angle angle, Voltage feedforward) {
    double rotations = angle.in(Rotations);
    double volts = feedforward.in(Volts);
    sender.sendIfMoved(
        positionRequest.withPosition(rotations).withFeedForward(volts),
        positionDeadbands,
        rotations,
        volts);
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
  public void reseed() {
    if (CRT) {
      seeded = false;
    }
  }

  @Override
  public long getControlSends() {
    return sender.getSendCount();
  }
}
