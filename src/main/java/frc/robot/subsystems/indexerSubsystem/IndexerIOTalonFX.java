package frc.robot.subsystems.indexerSubsystem;

import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Geometry.*;
import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Motors.*;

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

/**
 * One Kraken drives the spindexer and two Krakens drive the kicker. We run both open-loop with
 * voltage control and let them coast when idle.
 */
public class IndexerIOTalonFX implements IndexerIO {
    protected final TalonFX spindexer = new TalonFX(SPINDEXER_ID, BUS);
    protected final TalonFX kickerLeader = new TalonFX(KICKER_LEADER_ID, BUS);
    protected final TalonFX kickerFollower = new TalonFX(KICKER_FOLLOWER_ID, BUS);

    private final VoltageOut spindexerRequest = new VoltageOut(0).withEnableFOC(true);
    private final VoltageOut kickerRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals once and refresh them together in updateInputs().
    private final StatusSignal<Angle> spindexerPosition = spindexer.getPosition(false);
    private final StatusSignal<AngularVelocity> spindexerVelocity = spindexer.getVelocity(false);
    private final StatusSignal<Voltage> spindexerVoltage = spindexer.getMotorVoltage(false);
    private final StatusSignal<Current> spindexerStator = spindexer.getStatorCurrent(false);
    private final StatusSignal<Temperature> spindexerTemp = spindexer.getDeviceTemp(false);
    private final StatusSignal<Angle> kickerPosition = kickerLeader.getPosition(false);
    private final StatusSignal<AngularVelocity> kickerVelocity = kickerLeader.getVelocity(false);
    private final StatusSignal<Voltage> kickerVoltage = kickerLeader.getMotorVoltage(false);
    private final StatusSignal<Current> kickerStator = kickerLeader.getStatorCurrent(false);
    private final StatusSignal<Temperature> kickerTemp = kickerLeader.getDeviceTemp(false);

    public IndexerIOTalonFX() {
        PhoenixUtil.applyConfig(spindexer, config(SPINDEXER_INVERTED, SPINDEXER_GEAR_RATIO));
        var kickerConfig = config(KICKER_INVERTED, KICKER_GEAR_RATIO);
        PhoenixUtil.applyConfig(kickerLeader, kickerConfig);
        PhoenixUtil.applyConfig(kickerFollower, kickerConfig);

        kickerFollower.setControl(
                new Follower(
                        KICKER_LEADER_ID,
                        KICKER_FOLLOWER_OPPOSED
                                ? MotorAlignmentValue.Opposed
                                : MotorAlignmentValue.Aligned));

        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE,
                spindexerPosition,
                spindexerVelocity,
                spindexerVoltage,
                spindexerStator,
                kickerPosition,
                kickerVelocity,
                kickerVoltage,
                kickerStator);
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, spindexerTemp, kickerTemp);
        // The kicker follower still needs these two signals after we optimize the bus.
        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE,
                kickerLeader.getDutyCycle(false),
                kickerLeader.getTorqueCurrent(false));
        ParentDevice.optimizeBusUtilizationForAll(spindexer, kickerLeader, kickerFollower);
    }

    private static TalonFXConfiguration config(boolean inverted, double gearRatio) {
        var c = new TalonFXConfiguration();
        c.MotorOutput.withInverted(
                        inverted
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast);
        c.Feedback.withSensorToMechanismRatio(gearRatio);
        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);
        return c;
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
