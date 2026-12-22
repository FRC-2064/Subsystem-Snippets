package frc.robot.subsystems.shooterSubsystem;

import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Geometry.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Motors.*;
import static frc.robot.subsystems.shooterSubsystem.ShooterConstants.Flywheel.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;

/**
 * We let the Talon run its velocity controller in sim too. WPILib figures out how fast the flywheel
 * spins for the voltage we gave it, and we feed that velocity back into the Talon.
 */
public class FlywheelIOSim extends FlywheelIOTalonFX {
    private final FlywheelSim physics =
            new FlywheelSim(
                    Models.flywheelFromPhysicalConstants(
                            SIM_MOTORS, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
                    SIM_MOTORS);
    private final TalonFXSimState leaderSim = leader.getSimState();
    private final TalonFXSimState followerSim = follower.getSimState();
    private double rotorRotations = 0.0;

    public FlywheelIOSim() {
        leaderSim.Orientation =
                LEADER_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        leaderSim.setSupplyVoltage(battery);
        followerSim.setSupplyVoltage(battery);

        var dt = Constants.LOOP_PERIOD.in(Seconds);
        physics.setInputVoltage(leaderSim.getMotorVoltage());
        physics.update(dt);

        var rotorRps =
                RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond)
                        * GEAR_RATIO;
        rotorRotations += rotorRps * dt;
        leaderSim.setRawRotorPosition(rotorRotations);
        leaderSim.setRotorVelocity(rotorRps);

        super.updateInputs(inputs);
    }
}
