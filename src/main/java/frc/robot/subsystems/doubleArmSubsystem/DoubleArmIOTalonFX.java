package frc.robot.subsystems.doubleArmSubsystem;

import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Gains.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Geometry.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Motion.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Motors.*;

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
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Each joint has a Kraken with a 1:1 CANcoder fused into the Talon. We run Motion Magic with FOC
 * and pass in the coupled gravity feedforward from DoubleArmDynamics each loop.
 */
public class DoubleArmIOTalonFX implements DoubleArmIO {
    protected final TalonFX shoulder = new TalonFX(SHOULDER_ID, BUS);
    protected final CANcoder shoulderEncoder = new CANcoder(SHOULDER_CANCODER_ID, BUS);
    protected final TalonFX elbow = new TalonFX(ELBOW_ID, BUS);
    protected final CANcoder elbowEncoder = new CANcoder(ELBOW_CANCODER_ID, BUS);

    private final MotionMagicVoltage shoulderRequest =
            new MotionMagicVoltage(0).withEnableFOC(true);
    private final MotionMagicVoltage elbowRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut shoulderVoltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final VoltageOut elbowVoltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals once and refresh them together in updateInputs().
    private final StatusSignal<Angle> shoulderPosition = shoulder.getPosition(false);
    private final StatusSignal<AngularVelocity> shoulderVelocity = shoulder.getVelocity(false);
    private final StatusSignal<Voltage> shoulderVoltage = shoulder.getMotorVoltage(false);
    private final StatusSignal<Current> shoulderStator = shoulder.getStatorCurrent(false);
    private final StatusSignal<Current> shoulderSupply = shoulder.getSupplyCurrent(false);
    private final StatusSignal<Temperature> shoulderTemp = shoulder.getDeviceTemp(false);
    private final StatusSignal<Angle> elbowPosition = elbow.getPosition(false);
    private final StatusSignal<AngularVelocity> elbowVelocity = elbow.getVelocity(false);
    private final StatusSignal<Voltage> elbowVoltage = elbow.getMotorVoltage(false);
    private final StatusSignal<Current> elbowStator = elbow.getStatorCurrent(false);
    private final StatusSignal<Current> elbowSupply = elbow.getSupplyCurrent(false);
    private final StatusSignal<Temperature> elbowTemp = elbow.getDeviceTemp(false);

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
                        .withKS(Shoulder.S)
                        .withKV(Shoulder.V)
                        .withKA(Shoulder.A)
                        .withKP(Shoulder.P)
                        .withKD(Shoulder.D),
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
                        .withKS(Elbow.S)
                        .withKV(Elbow.V)
                        .withKA(Elbow.A)
                        .withKP(Elbow.P)
                        .withKD(Elbow.D),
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
        // The fused Talons still need these CANcoder frames after we optimize the bus.
        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE,
                shoulderEncoder.getPosition(false),
                shoulderEncoder.getVelocity(false),
                elbowEncoder.getPosition(false),
                elbowEncoder.getVelocity(false));
        ParentDevice.optimizeBusUtilizationForAll(shoulder, shoulderEncoder, elbow, elbowEncoder);
    }

    private static void configureEncoder(
            CANcoder encoder, Angle offset, boolean clockwisePositive) {
        var c = new CANcoderConfiguration();
        c.MagnetSensor.withMagnetOffset(offset)
                .withSensorDirection(
                        clockwisePositive
                                ? SensorDirectionValue.Clockwise_Positive
                                : SensorDirectionValue.CounterClockwise_Positive);
        PhoenixUtil.applyConfig(encoder, c);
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
        var c = new TalonFXConfiguration();
        c.MotorOutput.withInverted(
                        inverted
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);
        c.Feedback.withFeedbackRemoteSensorID(encoderId)
                .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                .withRotorToSensorRatio(gearRatio)
                .withSensorToMechanismRatio(1.0);
        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);
        c.withSlot0(gains);
        c.MotionMagic.withMotionMagicCruiseVelocity(cruiseVelocity)
                .withMotionMagicAcceleration(acceleration);
        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(max)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(min);
        PhoenixUtil.applyConfig(motor, c);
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
        shoulder.setControl(shoulderRequest.withPosition(angle).withFeedForward(feedforward));
    }

    @Override
    public void setElbowPosition(Angle angle, Voltage feedforward) {
        elbow.setControl(elbowRequest.withPosition(angle).withFeedForward(feedforward));
    }

    @Override
    public void setShoulderVoltage(Voltage voltage) {
        shoulder.setControl(shoulderVoltageRequest.withOutput(voltage));
    }

    @Override
    public void setElbowVoltage(Voltage voltage) {
        elbow.setControl(elbowVoltageRequest.withOutput(voltage));
    }

    @Override
    public void stop() {
        shoulder.setControl(neutralRequest);
        elbow.setControl(neutralRequest);
    }
}
