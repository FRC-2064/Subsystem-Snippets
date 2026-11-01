package frc.robot.subsystems.arm;

import static frc.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/** Simulated arm: real TalonFX IO plus a WPILib SingleJointedArmSim. */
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
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderSim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double armRotations = Radians.of(physics.getAngle()).in(Rotations);
    double armRotationsPerSecond =
        RadiansPerSecond.of(physics.getVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(armRotations * GEAR_RATIO);
    motorSim.setRotorVelocity(armRotationsPerSecond * GEAR_RATIO);
    encoderSim.setRawPosition(armRotations - CANCODER_OFFSET.in(Rotations));
    encoderSim.setVelocity(armRotationsPerSecond);

    super.updateInputs(inputs);
  }
}
