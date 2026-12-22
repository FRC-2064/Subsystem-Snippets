package frc.robot.subsystems.rotatingIntakeSubsystem;

import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Geometry.*;
import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Motors.*;
import static frc.robot.subsystems.rotatingIntakeSubsystem.RotatingIntakeConstants.Pivot.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * We let the Talon run Motion Magic in sim too. WPILib models the pivot with gravity using
 * SingleJointedArmSim, and we feed both the rotor and CANcoder states back to Phoenix.
 */
public class IntakePivotIOSim extends IntakePivotIOTalonFX {
    private final SingleJointedArmSim physics =
            new SingleJointedArmSim(
                    SIM_MOTOR,
                    GEAR_RATIO,
                    PIVOT_TYPE.simMoi.in(KilogramSquareMeters),
                    PIVOT_TYPE.simLength.in(Meters),
                    MIN_ANGLE.in(Radians),
                    MAX_ANGLE.in(Radians),
                    true,
                    SIM_STARTING_ANGLE.in(Radians));
    private final TalonFXSimState motorSim = motor.getSimState();
    private final CANcoderSimState encoderSim = encoder.getSimState();

    public IntakePivotIOSim() {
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
    public void updateInputs(IntakePivotIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        motorSim.setSupplyVoltage(battery);
        encoderSim.setSupplyVoltage(battery);

        physics.setInputVoltage(motorSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        var angle = Radians.of(physics.getAngle());
        var velocity = RadiansPerSecond.of(physics.getVelocity());
        motorSim.setRawRotorPosition(angle.in(Rotations) * GEAR_RATIO);
        motorSim.setRotorVelocity(velocity.in(RotationsPerSecond) * GEAR_RATIO);
        encoderSim.setRawPosition(angle.minus(CANCODER_OFFSET));
        encoderSim.setVelocity(velocity);

        super.updateInputs(inputs);
    }
}
