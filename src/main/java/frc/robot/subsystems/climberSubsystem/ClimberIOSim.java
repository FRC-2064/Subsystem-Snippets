package frc.robot.subsystems.climberSubsystem;

import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Geometry.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Motors.*;
import static frc.robot.subsystems.climberSubsystem.ClimberConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * We simulate the unloaded winch and the ratchet. We still need to tune the loaded gains with the
 * robot's weight on the climber.
 */
public class ClimberIOSim extends ClimberIOTalonFX {
    private final ElevatorSim physics =
            new ElevatorSim(
                    SIM_MOTORS,
                    GEAR_RATIO,
                    UNLOADED_MASS.in(Kilograms),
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
        var battery = RobotController.getBatteryVoltage();
        leaderSim.setSupplyVoltage(battery);
        followerSim.setSupplyVoltage(battery);

        var motorVolts = leaderSim.getMotorVoltage();
        // A one-way ratchet lets the winch reel in, but stops it from paying out while engaged.
        if (ratchetEngaged && motorVolts > 0.0) {
            motorVolts = 0.0;
        }

        physics.setInputVoltage(motorVolts);
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        // WPILib gives us meters. The Talon wants the rotations its encoder would see.
        var extension = Meters.of(physics.getPosition());
        var velocity = MetersPerSecond.of(physics.getVelocity());
        leaderSim.setRawRotorPosition(extension.in(Feet) * ROTOR_ROTATIONS_PER_FOOT);
        leaderSim.setRotorVelocity(velocity.in(FeetPerSecond) * ROTOR_ROTATIONS_PER_FOOT);

        super.updateInputs(inputs);
    }
}
