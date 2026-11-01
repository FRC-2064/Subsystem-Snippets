package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Simulated hood: real TalonFX IO plus a SingleJointedArmSim. Gravity is off in the sim because the
 * hood's zero is not horizontal; the real robot uses the Arm_Cosine offset instead.
 */
public class HoodIOSim extends HoodIOTalonFX {
  private final SingleJointedArmSim physics =
      new SingleJointedArmSim(
          SIM_MOTOR,
          GEAR_RATIO,
          SIM_MOI.in(KilogramSquareMeters),
          SIM_LENGTH.in(Meters),
          MIN_ANGLE.in(Radians),
          MAX_ANGLE.in(Radians),
          false,
          MIN_ANGLE.in(Radians));
  private final TalonFXSimState motorSim = motor.getSimState();
  private final CANcoderSimState encoderSim = encoder.getSimState();

  public HoodIOSim() {
    motorSim.Orientation =
        MOTOR_INVERTED
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    motorSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
    encoderSim.Orientation =
        CANCODER_CLOCKWISE_POSITIVE
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    double battery = RobotController.getBatteryVoltage();
    motorSim.setSupplyVoltage(battery);
    encoderSim.setSupplyVoltage(battery);

    physics.setInputVoltage(motorSim.getMotorVoltage());
    physics.update(Constants.LOOP_PERIOD.in(Seconds));

    double rotations = Radians.of(physics.getAngle()).in(Rotations);
    double rotationsPerSecond = RadiansPerSecond.of(physics.getVelocity()).in(RotationsPerSecond);
    motorSim.setRawRotorPosition(rotations * GEAR_RATIO);
    motorSim.setRotorVelocity(rotationsPerSecond * GEAR_RATIO);
    encoderSim.setRawPosition(rotations - CANCODER_OFFSET.in(Rotations));
    encoderSim.setVelocity(rotationsPerSecond);

    super.updateInputs(inputs);
  }
}
