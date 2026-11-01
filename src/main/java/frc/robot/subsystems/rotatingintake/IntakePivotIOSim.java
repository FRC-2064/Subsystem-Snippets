package frc.robot.subsystems.rotatingintake;

import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.*;
import static frc.robot.subsystems.rotatingintake.RotatingIntakeConstants.Pivot.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/** Simulated intake pivot: real TalonFX IO plus a SingleJointedArmSim sized by PIVOT_TYPE. */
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
