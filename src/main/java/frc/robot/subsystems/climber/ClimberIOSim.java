package frc.robot.subsystems.climber;

import static frc.robot.subsystems.climber.ClimberConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * Simulated climber. Runs the real TalonFX Motion Magic loop against an {@link ElevatorSim} and
 * enforces the mechanical ratchet (prevents upward motion when engaged).
 */
public class ClimberIOSim extends ClimberIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);

  private final ElevatorSim physics =
      new ElevatorSim(
          SIM_MOTORS,
          GEAR_RATIO,
          SIM_UNLOADED_MASS.in(Kilograms),
          DRUM_RADIUS.in(Meters),
          MIN_EXTENSION.in(Meters),
          MAX_EXTENSION.in(Meters),
          false,
          MIN_EXTENSION.in(Meters));
  private final TalonFXSimState leaderSim = leader.getSimState();
  private final TalonFXSimState followerSim = follower.getSimState();

  public ClimberIOSim() {
    leaderSim.Orientation =
        LEADER_INVERTED
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
  }

  @Override
  public void updateInputs(ClimberIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    leaderSim.setSupplyVoltage(battery);
    followerSim.setSupplyVoltage(battery);

    double motorVolts = leaderSim.getMotorVoltage();
    // Simulate one-way ratchet pawl: blocks extending upward while engaged.
    if (ratchetEngaged && motorVolts > 0.0) {
      motorVolts = 0.0;
    }

    physics.setInputVoltage(motorVolts);
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    leaderSim.setRawRotorPosition(physics.getPosition() * ROTOR_ROTATIONS_PER_METER);
    leaderSim.setRotorVelocity(physics.getVelocity() * ROTOR_ROTATIONS_PER_METER);

    super.updateInputs(inputs);
  }
}
