package frc.robot.subsystems.turretSubsystem;

import static frc.robot.subsystems.turretSubsystem.TurretConstants.Geometry.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Motors.*;
import static frc.robot.subsystems.turretSubsystem.TurretConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/**
 * We let the Talon run Motion Magic in sim too. WPILib integrates the turret angle from the motor
 * voltage, and we send the resulting rotor and CANcoder positions back into Phoenix.
 */
public class TurretIOSim extends TurretIOTalonFX {
    private final DCMotorSim physics =
            new DCMotorSim(
                    Models.singleJointedArmFromPhysicalConstants(
                            SIM_MOTOR, SIM_MOI.in(KilogramSquareMeters), GEAR_RATIO),
                    SIM_MOTOR);
    private final TalonFXSimState motorSim = motor.getSimState();
    private final CANcoderSimState encoderASim = encoderA.getSimState();
    private final CANcoderSimState encoderBSim = encoderB != null ? encoderB.getSimState() : null;

    public TurretIOSim() {
        physics.setState(SIM_STARTING_ANGLE.in(Radians), 0.0);
        motorSim.Orientation =
                MOTOR_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
        encoderASim.Orientation =
                ENCODER_A_CLOCKWISE_POSITIVE
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        if (encoderBSim != null) {
            encoderBSim.Orientation =
                    ENCODER_B_CLOCKWISE_POSITIVE
                            ? ChassisReference.Clockwise_Positive
                            : ChassisReference.CounterClockwise_Positive;
        }
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        motorSim.setSupplyVoltage(battery);
        encoderASim.setSupplyVoltage(battery);

        physics.setInputVoltage(motorSim.getMotorVoltage());
        physics.update(Constants.LOOP_PERIOD.in(Seconds));

        var turretRotations = Radians.of(physics.getAngularPosition()).in(Rotations);
        var turretRps = RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond);
        motorSim.setRawRotorPosition(turretRotations * GEAR_RATIO);
        motorSim.setRotorVelocity(turretRps * GEAR_RATIO);

        if (encoderBSim == null) {
            encoderASim.setRawPosition(turretRotations - ENCODER_A_OFFSET.in(Rotations));
            encoderASim.setVelocity(turretRps);
        } else {
            var ratioA = (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH;
            var ratioB = (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH;
            encoderBSim.setSupplyVoltage(battery);
            encoderASim.setRawPosition(turretRotations * ratioA - ENCODER_A_OFFSET.in(Rotations));
            encoderASim.setVelocity(turretRps * ratioA);
            encoderBSim.setRawPosition(turretRotations * ratioB - ENCODER_B_OFFSET.in(Rotations));
            encoderBSim.setVelocity(turretRps * ratioB);
        }

        super.updateInputs(inputs);
    }
}
