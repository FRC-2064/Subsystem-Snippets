package frc.robot.subsystems.elevator;

import static frc.robot.subsystems.elevator.ElevatorConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * Simulated elevator. Uses the real TalonFX IO (so the onboard Motion Magic loop runs) and feeds
 * the simulated motors from a WPILib ElevatorSim.
 */
public class ElevatorIOSim extends ElevatorIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);

  private final ElevatorSim physics =
      new ElevatorSim(
          SIM_MOTORS,
          GEAR_RATIO,
          CARRIAGE_MASS.in(Kilograms),
          DISTANCE_PER_ROTATION.in(Meters) / (2.0 * Math.PI),
          MIN_HEIGHT.in(Meters),
          MAX_HEIGHT.in(Meters),
          true,
          MIN_HEIGHT.in(Meters));
  private final TalonFXSimState leaderSim = leader.getSimState();
  private final TalonFXSimState followerSim = follower.getSimState();

  public ElevatorIOSim() {
    leaderSim.Orientation =
        LEADER_INVERTED
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(battery);
    followerSim.setSupplyVoltage(battery);

    physics.setInputVoltage(leaderSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    leaderSim.setRawRotorPosition(physics.getPosition() * ROTOR_ROTATIONS_PER_METER);
    leaderSim.setRotorVelocity(physics.getVelocity() * ROTOR_ROTATIONS_PER_METER);

    super.updateInputs(inputs);
  }
}
