package frc.robot.subsystems.pivotElevatorSubsystem;

import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Gains.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Geometry.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Motion.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Motors.*;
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
 * Hardware IO for the pivoting elevator: two Krakens with a fused CANcoder on the pivot, two
 * Krakens on the belt-driven telescope (configured in feet of travel), and one Kraken X44 with a
 * fused CANcoder on the wrist.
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
    private final MotionMagicVoltage telescopeRequest =
            new MotionMagicVoltage(0).withEnableFOC(true);
    private final MotionMagicVoltage wristRequest = new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut pivotVoltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final VoltageOut telescopeVoltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final VoltageOut wristVoltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals once and refresh them together in updateInputs().
    private final StatusSignal<Angle> pivotPosition = pivotLeader.getPosition(false);
    private final StatusSignal<AngularVelocity> pivotVelocity = pivotLeader.getVelocity(false);
    private final StatusSignal<Voltage> pivotVoltage = pivotLeader.getMotorVoltage(false);
    private final StatusSignal<Current> pivotStator = pivotLeader.getStatorCurrent(false);
    private final StatusSignal<Temperature> pivotTemp = pivotLeader.getDeviceTemp(false);
    private final StatusSignal<Angle> telescopePosition = telescopeLeader.getPosition(false);
    private final StatusSignal<AngularVelocity> telescopeVelocity =
            telescopeLeader.getVelocity(false);
    private final StatusSignal<Voltage> telescopeVoltage = telescopeLeader.getMotorVoltage(false);
    private final StatusSignal<Current> telescopeStator = telescopeLeader.getStatorCurrent(false);
    private final StatusSignal<Temperature> telescopeTemp = telescopeLeader.getDeviceTemp(false);
    private final StatusSignal<Angle> wristPosition = wrist.getPosition(false);
    private final StatusSignal<AngularVelocity> wristVelocity = wrist.getVelocity(false);
    private final StatusSignal<Voltage> wristVoltage = wrist.getMotorVoltage(false);
    private final StatusSignal<Current> wristStator = wrist.getStatorCurrent(false);
    private final StatusSignal<Temperature> wristTemp = wrist.getDeviceTemp(false);

    public PivotElevatorIOTalonFX() {
        configureEncoder(pivotEncoder, PIVOT_CANCODER_OFFSET, PIVOT_CANCODER_CLOCKWISE_POSITIVE);
        configureEncoder(wristEncoder, WRIST_CANCODER_OFFSET, WRIST_CANCODER_CLOCKWISE_POSITIVE);

        var pivotConfig = baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT);
        pivotConfig
                .Feedback
                .withFeedbackRemoteSensorID(PIVOT_CANCODER_ID)
                .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                .withRotorToSensorRatio(PIVOT_GEAR_RATIO)
                .withSensorToMechanismRatio(1.0);
        pivotConfig
                .Slot0
                .withKS(Pivot.S)
                .withKV(Pivot.V)
                .withKA(Pivot.A)
                .withKP(Pivot.P)
                .withKD(Pivot.D);
        pivotConfig
                .MotionMagic
                .withMotionMagicCruiseVelocity(PIVOT_CRUISE_VELOCITY)
                .withMotionMagicAcceleration(PIVOT_ACCELERATION);
        pivotConfig
                .SoftwareLimitSwitch
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(PIVOT_MAX)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(PIVOT_MIN);
        PhoenixUtil.applyConfig(pivotLeader, pivotConfig);

        // The telescope Talon divides rotor rotations by this ratio so goals, soft limits and
        // Motion Magic all speak feet of travel.
        var telescopeConfig = baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT);
        telescopeConfig.Feedback.withSensorToMechanismRatio(TELESCOPE_ROTOR_ROTATIONS_PER_FOOT);
        telescopeConfig
                .Slot0
                .withKS(Telescope.S)
                .withKV(Telescope.V)
                .withKA(Telescope.A)
                .withKP(Telescope.P)
                .withKD(Telescope.D);
        telescopeConfig
                .MotionMagic
                .withMotionMagicCruiseVelocity(TELESCOPE_CRUISE_VELOCITY.in(FeetPerSecond))
                .withMotionMagicAcceleration(TELESCOPE_ACCELERATION.in(FeetPerSecondPerSecond));
        telescopeConfig
                .SoftwareLimitSwitch
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_EXTENSION.in(Feet))
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_EXTENSION.in(Feet));
        PhoenixUtil.applyConfig(telescopeLeader, telescopeConfig);

        var wristConfig = baseConfig(WRIST_INVERTED, WRIST_STATOR_LIMIT);
        wristConfig
                .Feedback
                .withFeedbackRemoteSensorID(WRIST_CANCODER_ID)
                .withFeedbackSensorSource(FeedbackSensorSourceValue.FusedCANcoder)
                .withRotorToSensorRatio(WRIST_GEAR_RATIO)
                .withSensorToMechanismRatio(1.0);
        wristConfig
                .Slot0
                .withKS(Wrist.S)
                .withKV(Wrist.V)
                .withKA(Wrist.A)
                .withKP(Wrist.P)
                .withKD(Wrist.D);
        wristConfig
                .MotionMagic
                .withMotionMagicCruiseVelocity(WRIST_CRUISE_VELOCITY)
                .withMotionMagicAcceleration(WRIST_ACCELERATION);
        wristConfig
                .SoftwareLimitSwitch
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(WRIST_MAX)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(WRIST_MIN);
        PhoenixUtil.applyConfig(wrist, wristConfig);

        // Followers only mirror their leader; we leave soft limits off since we only zero leaders.
        PhoenixUtil.applyConfig(pivotFollower, baseConfig(PIVOT_INVERTED, PIVOT_STATOR_LIMIT));
        PhoenixUtil.applyConfig(
                telescopeFollower, baseConfig(TELESCOPE_INVERTED, TELESCOPE_STATOR_LIMIT));
        pivotFollower.setControl(
                new Follower(
                        PIVOT_LEADER_ID,
                        PIVOT_FOLLOWER_OPPOSED
                                ? MotorAlignmentValue.Opposed
                                : MotorAlignmentValue.Aligned));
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
        // Followers mirror these leader signals and fused Talons read these CANcoder frames.
        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE,
                pivotLeader.getDutyCycle(false),
                pivotLeader.getTorqueCurrent(false),
                telescopeLeader.getDutyCycle(false),
                telescopeLeader.getTorqueCurrent(false),
                pivotEncoder.getPosition(false),
                pivotEncoder.getVelocity(false),
                wristEncoder.getPosition(false),
                wristEncoder.getVelocity(false));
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
        var c = new TalonFXConfiguration();
        c.MotorOutput.withInverted(
                        inverted
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);
        c.CurrentLimits.withStatorCurrentLimit(statorLimit)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);
        return c;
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

        inputs.telescopePosition = Feet.of(telescopePosition.getValueAsDouble());
        inputs.telescopeVelocity = FeetPerSecond.of(telescopeVelocity.getValueAsDouble());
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
                telescopeRequest.withPosition(extension.in(Feet)).withFeedForward(feedforward));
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
                telescopeVoltageRequest
                        .withOutput(voltage)
                        .withIgnoreSoftwareLimits(ignoreSoftLimits));
    }

    @Override
    public void setWristVoltage(Voltage voltage) {
        wrist.setControl(wristVoltageRequest.withOutput(voltage));
    }

    @Override
    public boolean resetTelescopePosition(Distance extension) {
        return telescopeLeader.setPosition(extension.in(Feet)).isOK();
    }

    @Override
    public void stop() {
        pivotLeader.setControl(neutralRequest);
        telescopeLeader.setControl(neutralRequest);
        wrist.setControl(neutralRequest);
    }
}
