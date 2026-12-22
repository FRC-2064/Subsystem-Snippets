package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Rollers.Motors.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Rollers.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/**
 * Simulates the roller inertia with a DCMotorSim and feeds the rotor position and velocity back
 * into the Talon. Game piece stalls are not modeled here.
 */
public class IntakeRollersIOSim extends IntakeRollersIOTalonFX {
    private final DCMotorSim physics =
            new DCMotorSim(
                    Models.singleJointedArmFromPhysicalConstants(
                            SIM_MOTOR, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
                    SIM_MOTOR);
    private final TalonFXSimState motorSim = motor.getSimState();

    public IntakeRollersIOSim() {
        motorSim.Orientation =
                MOTOR_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    @Override
    public void updateInputs(IntakeRollersIOInputs inputs) {
        motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        physics.setInputVoltage(motorSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        var angle = Radians.of(physics.getAngularPosition());
        var velocity = RadiansPerSecond.of(physics.getAngularVelocity());
        motorSim.setRawRotorPosition(angle.in(Rotations) * GEAR_RATIO);
        motorSim.setRotorVelocity(velocity.in(RotationsPerSecond) * GEAR_RATIO);

        super.updateInputs(inputs);
    }
}
