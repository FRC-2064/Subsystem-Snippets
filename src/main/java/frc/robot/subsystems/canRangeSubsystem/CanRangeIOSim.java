package frc.robot.subsystems.canRangeSubsystem;

import static frc.robot.subsystems.canRangeSubsystem.CanRangeConstants.Simulation.SIM_EMPTY_DISTANCE;

import com.ctre.phoenix6.sim.CANrangeSimState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Distance;

/** Changing the distance in sim lets us try the same detection settings we use on the robot. */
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
