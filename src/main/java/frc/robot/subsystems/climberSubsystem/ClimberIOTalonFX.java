package frc.robot.subsystems.climberSubsystem;

import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Geometry.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Motion.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Motors.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Ratchet.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import frc.robot.subsystems.climberSubsystem.ClimberConstants.ClimbGains;
import frc.robot.subsystems.climberSubsystem.ClimberConstants.UnloadedGains;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.units.measure.*;

/**
 * Two Krakens drive the climber winch, with an optional PWM servo that drops a ratchet pawl into
 * the drum. We keep unloaded gains in Slot 0 and loaded climb gains in Slot 1.
 */
public class ClimberIOTalonFX implements ClimberIO {
    protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
    protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);
    private final PWM ratchetServo = HAS_RATCHET_SERVO ? new PWM(RATCHET_PWM_CHANNEL) : null;

    private final MotionMagicVoltage positionRequest =
            new MotionMagicVoltage(0).withEnableFOC(true);
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(true);
    private final NeutralOut neutralRequest = new NeutralOut();

    // Get the signals here and refresh them together in updateInputs().
    private final StatusSignal<Angle> position = leader.getPosition(false);
    private final StatusSignal<AngularVelocity> velocity = leader.getVelocity(false);
    private final StatusSignal<Voltage> appliedVoltage = leader.getMotorVoltage(false);
    private final StatusSignal<Current> statorCurrent = leader.getStatorCurrent(false);
    private final StatusSignal<Current> supplyCurrent = leader.getSupplyCurrent(false);
    private final StatusSignal<Temperature> temperature = leader.getDeviceTemp(false);

    protected boolean ratchetEngaged = true;

    public ClimberIOTalonFX() {
        var c = new TalonFXConfiguration();

        c.MotorOutput.withInverted(
                        LEADER_INVERTED
                                ? InvertedValue.Clockwise_Positive
                                : InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake);

        // The Talon divides rotor rotations by this ratio. That gives us feet of travel,
        // so we can use the same units for our goals, soft limits and Motion Magic.
        c.Feedback.withSensorToMechanismRatio(ROTOR_ROTATIONS_PER_FOOT);

        c.CurrentLimits.withStatorCurrentLimit(STATOR_LIMIT)
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(SUPPLY_LIMIT)
                .withSupplyCurrentLimitEnable(true);

        c.Slot0.withKS(UnloadedGains.S)
                .withKV(UnloadedGains.V)
                .withKA(UnloadedGains.A)
                .withKP(UnloadedGains.P)
                .withKD(UnloadedGains.D);

        c.Slot1.withKS(ClimbGains.S)
                .withKV(ClimbGains.V)
                .withKA(ClimbGains.A)
                .withKP(ClimbGains.P)
                .withKD(ClimbGains.D);

        c.MotionMagic.withMotionMagicCruiseVelocity(CRUISE_VELOCITY.in(FeetPerSecond))
                .withMotionMagicAcceleration(ACCELERATION.in(FeetPerSecondPerSecond));

        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_EXTENSION.in(Feet))
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_EXTENSION.in(Feet));
        PhoenixUtil.applyConfig(leader, c);

        // We only zero the leader. The follower has no idea where the winch is.
        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(false).withReverseSoftLimitEnable(false);
        PhoenixUtil.applyConfig(follower, c);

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

        setRatchetEngaged(true);
    }

    @Override
    public void updateInputs(ClimberIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVoltage, statorCurrent, supplyCurrent, temperature);
        inputs.leaderConnected = leader.isConnected();
        inputs.followerConnected = follower.isConnected();
        inputs.leaderReset = leader.hasResetOccurred();
        inputs.position = Feet.of(position.getValueAsDouble());
        inputs.velocity = FeetPerSecond.of(velocity.getValueAsDouble());
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.statorCurrent = statorCurrent.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.temperature = temperature.getValue();
        inputs.ratchetEngaged = ratchetEngaged;
    }

    @Override
    public void setPosition(Distance extension, int slot) {
        leader.setControl(positionRequest.withPosition(extension.in(Feet)).withSlot(slot));
    }

    @Override
    public void setVoltage(Voltage v, boolean ignoreSoftLimits) {
        leader.setControl(voltageRequest.withOutput(v).withIgnoreSoftwareLimits(ignoreSoftLimits));
    }

    @Override
    public void stop() {
        leader.setControl(neutralRequest);
    }

    @Override
    public void setRatchetEngaged(boolean engaged) {
        ratchetEngaged = engaged;
        if (ratchetServo != null) {
            ratchetServo.setPulseTimeMicroseconds(
                    engaged ? RATCHET_ENGAGED_US : RATCHET_DISENGAGED_US);
        }
    }

    @Override
    public boolean resetPosition(Distance extension) {
        return leader.setPosition(extension.in(Feet)).isOK();
    }
}
