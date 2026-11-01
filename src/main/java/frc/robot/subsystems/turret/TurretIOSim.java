package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/** Simulated turret: real TalonFX IO plus a DCMotorSim, with CANcoders for the selected mode. */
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
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderASim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double turretRotations = Radians.of(physics.getAngularPosition()).in(Rotations);
    double turretRps = RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(turretRotations * GEAR_RATIO);
    motorSim.setRotorVelocity(turretRps * GEAR_RATIO);

    if (encoderBSim == null) {
      encoderASim.setRawPosition(turretRotations - ENCODER_A_OFFSET.in(Rotations));
      encoderASim.setVelocity(turretRps);
    } else {
      double ratioA = (double) DRIVE_GEAR_TEETH / ENCODER_A_TEETH;
      double ratioB = (double) DRIVE_GEAR_TEETH / ENCODER_B_TEETH;
      encoderBSim.setSupplyVoltage(battery);
      encoderASim.setRawPosition(turretRotations * ratioA - ENCODER_A_OFFSET.in(Rotations));
      encoderASim.setVelocity(turretRps * ratioA);
      encoderBSim.setRawPosition(turretRotations * ratioB - ENCODER_B_OFFSET.in(Rotations));
      encoderBSim.setVelocity(turretRps * ratioB);
    }

    super.updateInputs(inputs);
  }
}
