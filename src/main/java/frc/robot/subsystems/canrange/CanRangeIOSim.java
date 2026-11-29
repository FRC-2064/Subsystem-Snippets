package frc.robot.subsystems.canrange;

import static frc.robot.subsystems.canrange.CanRangeConstants.SIM_EMPTY_DISTANCE;

import com.ctre.phoenix6.sim.CANrangeSimState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Distance;

/**
 * Simulated CANrange. Drives {@link CANrangeSimState} so the real Phoenix 6 proximity threshold and
 * hysteresis firmware logic run in simulation.
 */
public class CanRangeIOSim extends CanRangeIOPhoenix6 {
  private final CANrangeSimState simState = sensor.getSimState();
  private Distance simulatedDistance = SIM_EMPTY_DISTANCE;

  public CanRangeIOSim() {
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());
    simState.setDistance(simulatedDistance);
  }

  @Override
  public void setSimulatedDistance(Distance distance) {
    simulatedDistance = distance;
  }

  @Override
  public void updateInputs(CanRangeIOInputs inputs) {
    simState.setSupplyVoltage(RobotController.getBatteryVoltage());
    simState.setDistance(simulatedDistance);
    super.updateInputs(inputs);
  }
}
