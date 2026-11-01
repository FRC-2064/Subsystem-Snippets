package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Rollers.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/** Simulated rollers: real TalonFX IO plus a DCMotorSim. No game pieces are simulated. */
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
    motorSim.setRawRotorPosition(
        Radians.of(physics.getAngularPosition()).in(Rotations) * GEAR_RATIO);
    motorSim.setRotorVelocity(
        RadiansPerSecond.of(physics.getAngularVelocity()).in(RotationsPerSecond) * GEAR_RATIO);
    super.updateInputs(inputs);
  }
}
