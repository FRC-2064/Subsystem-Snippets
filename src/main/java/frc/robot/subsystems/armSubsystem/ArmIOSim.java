package frc.robot.subsystems.armSubsystem;

import static frc.robot.subsystems.armSubsystem.ArmConstants.Geometry.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Motors.*;
import static frc.robot.subsystems.armSubsystem.ArmConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * We let the Talon run Motion Magic in sim too. WPILib figures out how the arm moved with the
 * voltage we gave it, and we feed that angle back into the Kraken and CANcoder.
 */
public class ArmIOSim extends ArmIOTalonFX {
    private final SingleJointedArmSim physics =
            new SingleJointedArmSim(
                    SIM_MOTOR,
                    GEAR_RATIO,
                    ARM_MOI.in(KilogramSquareMeters),
                    ARM_LENGTH.in(Meters),
                    MIN_ANGLE.in(Radians),
                    MAX_ANGLE.in(Radians),
                    true,
                    SIM_STARTING_ANGLE.in(Radians));
    private final TalonFXSimState motorSim = motor.getSimState();
    private final CANcoderSimState encoderSim = encoder.getSimState();

    public ArmIOSim() {
        motorSim.Orientation =
                MOTOR_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        encoderSim.Orientation =
                CANCODER_CLOCKWISE_POSITIVE
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
    }

    @Override
    public void updateInputs(ArmIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        motorSim.setSupplyVoltage(battery);
        encoderSim.setSupplyVoltage(battery);

        physics.setInputVoltage(motorSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        // WPILib gives us radians. Phoenix expects rotor rotations and raw CANcoder rotations.
        var angle = Radians.of(physics.getAngle());
        var velocity = RadiansPerSecond.of(physics.getVelocity());
        motorSim.setRawRotorPosition(angle.in(Rotations) * GEAR_RATIO);
        motorSim.setRotorVelocity(velocity.in(RotationsPerSecond) * GEAR_RATIO);
        encoderSim.setRawPosition(angle.in(Rotations) - CANCODER_OFFSET.in(Rotations));
        encoderSim.setVelocity(velocity.in(RotationsPerSecond));

        super.updateInputs(inputs);
    }
}
