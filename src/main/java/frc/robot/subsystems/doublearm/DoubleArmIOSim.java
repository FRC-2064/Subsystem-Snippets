package frc.robot.subsystems.doublearm;

import static frc.robot.subsystems.doublearm.DoubleArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/** Simulated double-jointed arm: real TalonFX IO plus {@link DoubleArmDynamics}. */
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
    double battery = RobotController.getBatteryVoltage();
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

    double shoulderRotations = Radians.of(state[0]).in(Rotations);
    double elbowRotations = Radians.of(state[1]).in(Rotations);
    double shoulderRps = RadiansPerSecond.of(state[2]).in(RotationsPerSecond);
    double elbowRps = RadiansPerSecond.of(state[3]).in(RotationsPerSecond);

    shoulderSim.setRawRotorPosition(shoulderRotations * SHOULDER_GEAR_RATIO);
    shoulderSim.setRotorVelocity(shoulderRps * SHOULDER_GEAR_RATIO);
    elbowSim.setRawRotorPosition(elbowRotations * ELBOW_GEAR_RATIO);
    elbowSim.setRotorVelocity(elbowRps * ELBOW_GEAR_RATIO);
    shoulderEncoderSim.setRawPosition(shoulderRotations - SHOULDER_CANCODER_OFFSET.in(Rotations));
    shoulderEncoderSim.setVelocity(shoulderRps);
    elbowEncoderSim.setRawPosition(elbowRotations - ELBOW_CANCODER_OFFSET.in(Rotations));
    elbowEncoderSim.setVelocity(elbowRps);

    super.updateInputs(inputs);
  }
}
