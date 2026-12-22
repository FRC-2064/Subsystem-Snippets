package frc.robot.subsystems.armSubsystem;

import static frc.robot.subsystems.armSubsystem.ArmConstants.Gains.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Geometry.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Motion.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Motors.*;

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
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * One Kraken drives the arm with a 1:1 CANcoder fused into the Talon. Because the CANcoder is
 * absolute, the arm knows its angle right when the robot boots.
 */
public class ArmIOTalonFX implements ArmIO {
    protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
    protected final CANcoder encoder = new CANcoder(CANCODER_ID, BUS);

    private final MotionMagicVoltage positionRequest =
            new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals once and refresh them together in updateInputs().
    private final StatusSignal<Angle> position = motor.getPosition(false);
    private final StatusSignal<AngularVelocity> velocity = motor.getVelocity(false);
    private final StatusSignal<Voltage> appliedVoltage = motor.getMotorVoltage(false);
    private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent(false);
    private final StatusSignal<Current> supplyCurrent = motor.getSupplyCurrent(false);
    private final StatusSignal<Temperature> temperature = motor.getDeviceTemp(false);
    private final StatusSignal<Angle> absolutePosition = encoder.getAbsolutePosition(false);

    public ArmIOTalonFX() {
        var encoderConfig = new CANcoderConfiguration();
        encoderConfig
                .MagnetSensor
                .withMagnetOffset(CANCODER_OFFSET)
                .withSensorDirection(
                        CANCODER_CLOCKWISE_POSITIVE
                                ? SensorDirectionValue.Clockwise_Positive
                                : SensorDirectionValue.CounterClockwise_Positive);
        PhoenixUtil.applyConfig(encoder, encoderConfig);

        var motorConfig = new TalonFXConfiguration();
        motorConfig
                .MotorOutput
                .withInverted(
                        MOTOR_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);

        // FusedCANcoder combines the CANcoder's absolute angle with the Kraken's fast rotor
        // encoder, so we get both boot-time accuracy and crisp velocity feedback.
        motorConfig
                .Feedback
                .withFeedbackRemoteSensorID(CANCODER_ID)
                .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                .withRotorToSensorRatio(GEAR_RATIO)
                .withSensorToMechanismRatio(1.0);

        motorConfig
                .CurrentLimits
                .withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);

        motorConfig
                .Slot0
                .withKS(S)
                .withKG(G)
                .withKV(V)
                .withKA(A)
                .withKP(P)
                .withKD(D)
                .withGravityType(GravityTypeValue.Arm_Cosine);

        motorConfig
                .MotionMagic
                .withMotionMagicCruiseVelocity(CRUISE_VELOCITY)
                .withMotionMagicAcceleration(ACCELERATION);

        motorConfig
                .SoftwareLimitSwitch
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_ANGLE)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_ANGLE);
        PhoenixUtil.applyConfig(motor, motorConfig);

        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature, absolutePosition);
        // The fused Talon still needs these CANcoder frames after we optimize the bus.
        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, encoder.getPosition(false), encoder.getVelocity(false));
        ParentDevice.optimizeBusUtilizationForAll(motor, encoder);
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position,
                velocity,
                appliedVoltage,
                statorCurrent,
                supplyCurrent,
                temperature,
                absolutePosition);
        inputs.motorConnected = motor.isConnected();
        inputs.encoderConnected = encoder.isConnected();
        inputs.position = position.getValue();
        inputs.velocity = velocity.getValue();
        inputs.absolutePosition = absolutePosition.getValue();
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.statorCurrent = statorCurrent.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.temperature = temperature.getValue();
    }

    @Override
    public void setPosition(Angle angle) {
        motor.setControl(positionRequest.withPosition(angle));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public void stop() {
        motor.setControl(neutralRequest);
    }
}
