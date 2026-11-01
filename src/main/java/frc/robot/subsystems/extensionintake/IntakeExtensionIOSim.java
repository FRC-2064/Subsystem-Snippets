package frc.robot.subsystems.extensionintake;

import static frc.robot.subsystems.extensionintake.ExtensionIntakeConstants.Extension.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/** Simulated slide: real TalonFX IO plus an ElevatorSim with gravity off (horizontal). */
public class IntakeExtensionIOSim extends IntakeExtensionIOTalonFX {
  private static final double ROTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / DISTANCE_PER_ROTATION.in(Meters);

  private final ElevatorSim physics =
      new ElevatorSim(
          SIM_MOTOR,
          GEAR_RATIO,
          SIM_MASS.in(Kilograms),
          DISTANCE_PER_ROTATION.in(Meters) / (2.0 * Math.PI),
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
    motorSim.setRawRotorPosition(physics.getPosition() * ROTOR_ROTATIONS_PER_METER);
    motorSim.setRotorVelocity(physics.getVelocity() * ROTOR_ROTATIONS_PER_METER);
    super.updateInputs(inputs);
  }
}
