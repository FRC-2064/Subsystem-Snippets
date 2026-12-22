package frc.robot.subsystems.extensionIntakeSubsystem;

import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Geometry.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Motors.*;
import static frc.robot.subsystems.extensionIntakeSubsystem.ExtensionIntakeConstants.Extension.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/**
 * We reuse WPILib's ElevatorSim with gravity turned off to model the horizontal slide, then feed
 * the simulated rotor position back into the Talon.
 */
public class IntakeExtensionIOSim extends IntakeExtensionIOTalonFX {
    private static final double PITCH_RADIUS_METERS = PINION_PITCH_DIAMETER.in(Meters) / 2.0;

    private final ElevatorSim physics =
            new ElevatorSim(
                    SIM_MOTOR,
                    GEAR_RATIO,
                    SLIDE_MASS.in(Kilograms),
                    PITCH_RADIUS_METERS,
                    MIN_EXTENSION.in(Meters),
                    MAX_EXTENSION.in(Meters),
                    false,
                    MIN_EXTENSION.in(Meters));
    private final TalonFXSimState motorSim = motor.getSimState();

    public IntakeExtensionIOSim() {
        motorSim.Orientation =
                MOTOR_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    @Override
    public void updateInputs(IntakeExtensionIOInputs inputs) {
        motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        physics.setInputVoltage(motorSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        // WPILib gives us meters. The Talon wants the rotations its encoder would see.
        var extension = Meters.of(physics.getPosition());
        var velocity = MetersPerSecond.of(physics.getVelocity());
        motorSim.setRawRotorPosition(extension.in(Inches) * ROTOR_ROTATIONS_PER_INCH);
        motorSim.setRotorVelocity(velocity.in(InchesPerSecond) * ROTOR_ROTATIONS_PER_INCH);

        super.updateInputs(inputs);
    }
}
