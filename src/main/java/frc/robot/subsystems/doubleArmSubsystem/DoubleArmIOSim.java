package frc.robot.subsystems.doubleArmSubsystem;

import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Geometry.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Motors.*;
import static frc.robot.subsystems.doubleArmSubsystem.DoubleArmConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/**
 * We let both Talons run Motion Magic in sim too. DoubleArmDynamics integrates the coupled two-link
 * physics from the motor voltages and feeds the resulting angles back to both Krakens and
 * CANcoders.
 */
public class DoubleArmIOSim extends DoubleArmIOTalonFX {
    private final DoubleArmDynamics dynamics = new DoubleArmDynamics();
    private double[] state = {
        SIM_STARTING_SHOULDER.in(Radians), SIM_STARTING_ELBOW.in(Radians), 0.0, 0.0
    };

    private final TalonFXSimState shoulderSim = shoulder.getSimState();
    private final TalonFXSimState elbowSim = elbow.getSimState();
    private final CANcoderSimState shoulderEncoderSim = shoulderEncoder.getSimState();
    private final CANcoderSimState elbowEncoderSim = elbowEncoder.getSimState();

    public DoubleArmIOSim() {
        shoulderSim.Orientation = orientation(SHOULDER_INVERTED);
        elbowSim.Orientation = orientation(ELBOW_INVERTED);
        shoulderEncoderSim.Orientation = orientation(SHOULDER_CANCODER_CLOCKWISE_POSITIVE);
        elbowEncoderSim.Orientation = orientation(ELBOW_CANCODER_CLOCKWISE_POSITIVE);
        shoulderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        elbowSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    private static ChassisReference orientation(boolean clockwisePositive) {
        return clockwisePositive
                ? ChassisReference.Clockwise_Positive
                : ChassisReference.CounterClockwise_Positive;
    }

    @Override
    public void updateInputs(DoubleArmIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        shoulderSim.setSupplyVoltage(battery);
        elbowSim.setSupplyVoltage(battery);
        shoulderEncoderSim.setSupplyVoltage(battery);
        elbowEncoderSim.setSupplyVoltage(battery);

        state =
                dynamics.simulate(
                        state,
                        shoulderSim.getMotorVoltage(),
                        elbowSim.getMotorVoltage(),
                        Constants.LOOP_PERIOD.in(Seconds));

        // Dynamics gives us radians. Phoenix expects rotor rotations and raw CANcoder rotations.
        var shoulderAngle = Radians.of(state[0]);
        var elbowAngle = Radians.of(state[1]);
        var shoulderVelocity = RadiansPerSecond.of(state[2]);
        var elbowVelocity = RadiansPerSecond.of(state[3]);

        shoulderSim.setRawRotorPosition(shoulderAngle.in(Rotations) * SHOULDER_GEAR_RATIO);
        shoulderSim.setRotorVelocity(shoulderVelocity.in(RotationsPerSecond) * SHOULDER_GEAR_RATIO);
        elbowSim.setRawRotorPosition(elbowAngle.in(Rotations) * ELBOW_GEAR_RATIO);
        elbowSim.setRotorVelocity(elbowVelocity.in(RotationsPerSecond) * ELBOW_GEAR_RATIO);
        shoulderEncoderSim.setRawPosition(
                shoulderAngle.in(Rotations) - SHOULDER_CANCODER_OFFSET.in(Rotations));
        shoulderEncoderSim.setVelocity(shoulderVelocity.in(RotationsPerSecond));
        elbowEncoderSim.setRawPosition(
                elbowAngle.in(Rotations) - ELBOW_CANCODER_OFFSET.in(Rotations));
        elbowEncoderSim.setVelocity(elbowVelocity.in(RotationsPerSecond));

        super.updateInputs(inputs);
    }
}
