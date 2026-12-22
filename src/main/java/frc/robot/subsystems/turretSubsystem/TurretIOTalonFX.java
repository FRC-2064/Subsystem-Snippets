package frc.robot.subsystems.turretSubsystem;

import static frc.robot.subsystems.turretSubsystem.TurretConstants.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Gains.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Geometry.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Motion.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Motors.*;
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
import frc.robot.lib.CrtSolver;
import frc.robot.lib.PhoenixUtil;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.units.measure.*;

/**
 * One Kraken drives the turret with Motion Magic. In CRT mode we seed the motor's internal encoder
 * from two CANcoders; in single mode we fuse one CANcoder directly into the Kraken.
 */
public class TurretIOTalonFX implements TurretIO {
    private static final boolean CRT = SENSOR_MODE == SensorMode.DUAL_CANCODER_CRT;

    protected final TalonFX motor = new TalonFX(MOTOR_ID, BUS);
    protected final CANcoder encoderA = new CANcoder(ENCODER_A_ID, BUS);

    /** Null in single-CANcoder mode. */
    protected final CANcoder encoderB = CRT ? new CANcoder(ENCODER_B_ID, BUS) : null;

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
    private final StatusSignal<Angle> absoluteA = encoderA.getAbsolutePosition(false);
    private final StatusSignal<Angle> absoluteB = CRT ? encoderB.getAbsolutePosition(false) : null;
    private final List<BaseStatusSignal> signals = new ArrayList<>();

    private boolean seeded = !CRT;

    public TurretIOTalonFX() {
        configureEncoder(encoderA, ENCODER_A_OFFSET, ENCODER_A_CLOCKWISE_POSITIVE);
        if (CRT) {
            configureEncoder(encoderB, ENCODER_B_OFFSET, ENCODER_B_CLOCKWISE_POSITIVE);
        }

        var c = new TalonFXConfiguration();
        c.MotorOutput.withInverted(
                        MOTOR_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);

        if (CRT) {
            c.Feedback.withSensorToMechanismRatio(GEAR_RATIO);
        } else {
            c.Feedback.withFeedbackRemoteSensorID(ENCODER_A_ID)
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                    .withRotorToSensorRatio(GEAR_RATIO)
                    .withSensorToMechanismRatio(1.0);
        }

        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);

        c.Slot0.withKS(S).withKV(V).withKA(A).withKP(P).withKD(D);

        c.MotionMagic.withMotionMagicCruiseVelocity(CRUISE_VELOCITY)
                .withMotionMagicAcceleration(ACCELERATION);

        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_ANGLE)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_ANGLE);
        PhoenixUtil.applyConfig(motor, c);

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
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
        if (CRT) {
            // Keep both CRT CANcoders fast so boot seeding and reseed() have minimal skew.
            BaseStatusSignal.setUpdateFrequencyForAll(FAST_SIGNAL_RATE, absoluteA, absoluteB);
            ParentDevice.optimizeBusUtilizationForAll(motor, encoderA, encoderB);
        } else {
            BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, absoluteA);
            // The fused Talon still needs these CANcoder frames after we optimize the bus.
            BaseStatusSignal.setUpdateFrequencyForAll(
                    FAST_SIGNAL_RATE, encoderA.getPosition(false), encoderA.getVelocity(false));
            ParentDevice.optimizeBusUtilizationForAll(motor, encoderA);
        }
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

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        BaseStatusSignal.refreshAll(signals);
        inputs.motorConnected = motor.isConnected();
        inputs.encoderAConnected = encoderA.isConnected();
        inputs.encoderBConnected = !CRT || encoderB.isConnected();
        if (CRT && motor.hasResetOccurred()) {
            seeded = false;
        }
        // Report seeded before trying to seed so this loop's position is never mistaken for
        // absolute.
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
                            if (motor.setPosition(angle).isOK()) {
                                seeded = true;
                            }
                        });
    }

    @Override
    public void setPosition(Angle angle, Voltage feedforward) {
        motor.setControl(positionRequest.withPosition(angle).withFeedForward(feedforward));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public void stop() {
        motor.setControl(neutralRequest);
    }

    @Override
    public void reseed() {
        if (CRT) {
            seeded = false;
        }
    }
}
