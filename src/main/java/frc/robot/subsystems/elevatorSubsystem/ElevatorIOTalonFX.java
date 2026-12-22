package frc.robot.subsystems.elevatorSubsystem;

import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Gains.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Geometry.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Motion.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Motors.*;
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
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.lib.PhoenixUtil;
import org.wpilib.units.measure.*;

/**
 * We have two Krakens on the elevator. We give the leader a height and have the other motor follow
 * its output.
 */
public class ElevatorIOTalonFX implements ElevatorIO {
    protected final TalonFX leader = new TalonFX(LEADER_ID, BUS);
    protected final TalonFX follower = new TalonFX(FOLLOWER_ID, BUS);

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

    public ElevatorIOTalonFX() {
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

        c.Slot0.withKS(S)
                .withKG(G)
                .withKV(V)
                .withKA(A)
                .withKP(P)
                .withKD(D)
                .withGravityType(GravityTypeValue.Elevator_Static);

        c.MotionMagic.withMotionMagicCruiseVelocity(CRUISE_VELOCITY.in(FeetPerSecond))
                .withMotionMagicAcceleration(ACCELERATION.in(FeetPerSecondPerSecond));

        c.SoftwareLimitSwitch.withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(MAX_HEIGHT.in(Feet))
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(MIN_HEIGHT.in(Feet));
        PhoenixUtil.applyConfig(leader, c);

        // We only zero the leader. The follower has no idea where the carriage is.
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
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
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
    }

    @Override
    public void setPosition(Distance h) {
        leader.setControl(positionRequest.withPosition(h.in(Feet)));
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
    public boolean resetPosition(Distance h) {
        return leader.setPosition(h.in(Feet)).isOK();
    }
}
