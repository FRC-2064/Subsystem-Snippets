package frc.robot.subsystems.pivotelevator;

import static frc.robot.subsystems.pivotelevator.PivotElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/** Simulated pivoting elevator: real TalonFX IO plus {@link PivotElevatorDynamics}. */
public class PivotElevatorIOSim extends PivotElevatorIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      TELESCOPE_GEAR_RATIO / TELESCOPE_DISTANCE_PER_ROTATION.in(Meters);

  private final PivotElevatorDynamics dynamics = new PivotElevatorDynamics();
  private double[] state = {
    SIM_STARTING_PIVOT.in(Radians), 0.0, SIM_STARTING_WRIST.in(Radians), 0.0, 0.0, 0.0
  };

  private final TalonFXSimState pivotSim = pivotLeader.getSimState();
  private final TalonFXSimState pivotFollowerSim = pivotFollower.getSimState();
  private final CANcoderSimState pivotEncoderSim = pivotEncoder.getSimState();
  private final TalonFXSimState telescopeSim = telescopeLeader.getSimState();
  private final TalonFXSimState telescopeFollowerSim = telescopeFollower.getSimState();
  private final TalonFXSimState wristSim = wrist.getSimState();
  private final CANcoderSimState wristEncoderSim = wristEncoder.getSimState();

  public PivotElevatorIOSim() {
    pivotSim.Orientation = orientation(PIVOT_INVERTED);
    telescopeSim.Orientation = orientation(TELESCOPE_INVERTED);
    wristSim.Orientation = orientation(WRIST_INVERTED);
    pivotEncoderSim.Orientation = orientation(PIVOT_CANCODER_CLOCKWISE_POSITIVE);
    wristEncoderSim.Orientation = orientation(WRIST_CANCODER_CLOCKWISE_POSITIVE);
    pivotSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    pivotFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    telescopeSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    telescopeFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    wristSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
  }

  private static ChassisReference orientation(boolean clockwisePositive) {
    return clockwisePositive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(PivotElevatorIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    pivotSim.setSupplyVoltage(battery);
    pivotFollowerSim.setSupplyVoltage(battery);
    pivotEncoderSim.setSupplyVoltage(battery);
    telescopeSim.setSupplyVoltage(battery);
    telescopeFollowerSim.setSupplyVoltage(battery);
    wristSim.setSupplyVoltage(battery);
    wristEncoderSim.setSupplyVoltage(battery);

    state =
        dynamics.simulate(
            state,
            pivotSim.getMotorVoltage(),
            telescopeSim.getMotorVoltage(),
            wristSim.getMotorVoltage(),
            Constants.LOOP_PERIOD.in(Seconds));

    double pivotRotations = Radians.of(state[0]).in(Rotations);
    double pivotRps = RadiansPerSecond.of(state[3]).in(RotationsPerSecond);
    double wristRotations = Radians.of(state[2]).in(Rotations);
    double wristRps = RadiansPerSecond.of(state[5]).in(RotationsPerSecond);

    pivotSim.setRawRotorPosition(pivotRotations * PIVOT_GEAR_RATIO);
    pivotSim.setRotorVelocity(pivotRps * PIVOT_GEAR_RATIO);
    pivotEncoderSim.setRawPosition(pivotRotations - PIVOT_CANCODER_OFFSET.in(Rotations));
    pivotEncoderSim.setVelocity(pivotRps);

    telescopeSim.setRawRotorPosition(state[1] * ROTOR_ROTATIONS_PER_METER);
    telescopeSim.setRotorVelocity(state[4] * ROTOR_ROTATIONS_PER_METER);

    wristSim.setRawRotorPosition(wristRotations * WRIST_GEAR_RATIO);
    wristSim.setRotorVelocity(wristRps * WRIST_GEAR_RATIO);
    wristEncoderSim.setRawPosition(wristRotations - WRIST_CANCODER_OFFSET.in(Rotations));
    wristEncoderSim.setVelocity(wristRps);

    super.updateInputs(inputs);
  }
}
