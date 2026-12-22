package frc.robot.subsystems.shooterSubsystem;

import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Gains.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Geometry.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Motors.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Signals.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * Two Krakens spin the flywheel together. We send velocity targets to the leader, let the follower
 * mirror it, and leave both in coast mode so we don't fight the wheel's momentum when we idle.
 */
public class FlywheelIOTalonFX implements FlywheelIO {
    protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
    protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals once and refresh them together in updateInputs().
    private final StatusSignal<Angle> position = leader.getPosition(false);
    private final StatusSignal<AngularVelocity> velocity = leader.getVelocity(false);
    private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage(false);
    private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent(false);
    private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent(false);
    private final StatusSignal<Temperature> temperature = leader.getDeviceTemp(false);

    public FlywheelIOTalonFX() {
        var c = new TalonFXConfiguration();
        c.MotorOutput.withInverted(
                        LEADER_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast);

        c.Feedback.withSensorToMechanismRatio(GEAR_RATIO);

        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);

        c.Slot0.withKS(S).withKV(V).withKA(A).withKP(P);

        PhoenixUtil.applyConfig(leader, c);
        PhoenixUtil.applyConfig(follower, c);

        // Sent once; Phoenix keeps re-sending the follower request in the background.
        follower.setControl(
                new Follower(
                        LEADER_ID,
                        FOLLOWER_OPPOSED
                                ? MotorAlignmentValue.Opposed
                                : MotorAlignmentValue.Aligned));

        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, position, velocity, appliedVoltage, statorCurrent, supplyCurrent);
        BaseStatusSignal.setUpdateFrequencyForAll(SLOW_SIGNAL_RATE, temperature);
        // The follower still needs these two signals after we optimize the bus.
        BaseStatusSignal.setUpdateFrequencyForAll(
                FAST_SIGNAL_RATE, leader.getDutyCycle(false), leader.getTorqueCurrent(false));
        ParentDevice.optimizeBusUtilizationForAll(leader, follower);
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
        inputs.leaderConnected = leader.isConnected();
        inputs.followerConnected = follower.isConnected();
        inputs.position = position.getValue();
        inputs.velocity = velocity.getValue();
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.statorCurrent = statorCurrent.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.temperature = temperature.getValue();
    }

    @Override
    public void setVelocity(AngularVelocity target) {
        leader.setControl(velocityRequest.withVelocity(target));
    }

    @Override
    public void setVoltage(Voltage voltage) {
        leader.setControl(voltageRequest.withOutput(voltage));
    }

    @Override
    public void stop() {
        leader.setControl(neutralRequest);
    }
}
