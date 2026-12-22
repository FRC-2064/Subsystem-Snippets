package frc.robot.subsystems.elevatorSubsystem;

import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Geometry.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Motors.*;
import static frc.robot.subsystems.elevatorSubsystem.ElevatorConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * We let the Talon run Motion Magic in sim too. WPILib figures out how far the carriage moved with
 * the voltage we gave it, and we send that position back to the Talon.
 */
public class ElevatorIOSim extends ElevatorIOTalonFX {
    // ElevatorSim takes a radius in meters. One turn moves the belt by the pitch
    // circumference of the pulley.
    private static final double PITCH_RADIUS_METERS =
            TRAVEL_PER_REVOLUTION.in(Meters) / (2 * Math.PI);

    private final ElevatorSim physics =
            new ElevatorSim(
                    SIM_MOTORS,
                    GEAR_RATIO,
                    CARRIAGE_MASS.in(Kilograms),
                    PITCH_RADIUS_METERS,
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
        var battery = RobotController.getBatteryVoltage();
        leaderSim.setSupplyVoltage(battery);
        followerSim.setSupplyVoltage(battery);

        physics.setInputVoltage(leaderSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        // WPILib gives us meters. The Talon wants the rotations its encoder would see.
        var h = Meters.of(physics.getPosition());
        var v = MetersPerSecond.of(physics.getVelocity());
        leaderSim.setRawRotorPosition(h.in(Feet) * ROTOR_ROTATIONS_PER_FOOT);
        leaderSim.setRotorVelocity(v.in(FeetPerSecond) * ROTOR_ROTATIONS_PER_FOOT);

        super.updateInputs(inputs);
    }
}
