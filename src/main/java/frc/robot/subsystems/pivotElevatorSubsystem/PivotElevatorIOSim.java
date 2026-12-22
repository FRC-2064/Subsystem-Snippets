package frc.robot.subsystems.pivotElevatorSubsystem;

import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Geometry.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Motors.*;
import static frc.robot.subsystems.pivotElevatorSubsystem.PivotElevatorConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.system.RobotController;

/**
 * We let the Talons run Motion Magic in sim too. PivotElevatorDynamics steps the coupled
 * pivot/telescope/wrist physics from the motor voltages and sends the resulting rotor and CANcoder
 * positions back to Phoenix.
 */
public class PivotElevatorIOSim extends PivotElevatorIOTalonFX {
    private final PivotElevatorDynamics dynamics = new PivotElevatorDynamics();
    private double[] state = {
        SIM_STARTING_PIVOT.in(Radians),
        MIN_EXTENSION.in(Meters),
        SIM_STARTING_WRIST.in(Radians),
        0.0,
        0.0,
        0.0
    };

    private final TalonFXSimState pivotSim = pivotLeader.getSimState();
    private final TalonFXSimState pivotFollowerSim = pivotFollower.getSimState();
    private final CANcoderSimState pivotEncoderSim = pivotEncoder.getSimState();
    private final TalonFXSimState telescopeSim = telescopeLeader.getSimState();
    private final TalonFXSimState telescopeFollowerSim = telescopeFollower.getSimState();
    private final TalonFXSimState wristSim = wrist.getSimState();
    private final CANcoderSimState wristEncoderSim = wristEncoder.getSimState();

    public PivotElevatorIOSim() {
        pivotSim.Orientation = orientation(PIVOT_INVERTED);
        telescopeSim.Orientation = orientation(TELESCOPE_INVERTED);
        wristSim.Orientation = orientation(WRIST_INVERTED);
        pivotEncoderSim.Orientation = orientation(PIVOT_CANCODER_CLOCKWISE_POSITIVE);
        wristEncoderSim.Orientation = orientation(WRIST_CANCODER_CLOCKWISE_POSITIVE);
        pivotSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        pivotFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        telescopeSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        telescopeFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        wristSim.setMotorType(TalonFXSimState.MotorType.KrakenX44);
    }

    private static ChassisReference orientation(boolean clockwisePositive) {
        return clockwisePositive
                ? ChassisReference.Clockwise_Positive
                : ChassisReference.CounterClockwise_Positive;
    }

    @Override
    public void updateInputs(PivotElevatorIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        pivotSim.setSupplyVoltage(battery);
        pivotFollowerSim.setSupplyVoltage(battery);
        pivotEncoderSim.setSupplyVoltage(battery);
        telescopeSim.setSupplyVoltage(battery);
        telescopeFollowerSim.setSupplyVoltage(battery);
        wristSim.setSupplyVoltage(battery);
        wristEncoderSim.setSupplyVoltage(battery);

        state =
                dynamics.simulate(
                        state,
                        pivotSim.getMotorVoltage(),
                        telescopeSim.getMotorVoltage(),
                        wristSim.getMotorVoltage(),
                        Constants.LOOP_PERIOD.in(Seconds));

        var pivotAngle = Radians.of(state[0]);
        var pivotVelocity = RadiansPerSecond.of(state[3]);
        var extension = Meters.of(state[1]);
        var extensionVelocity = MetersPerSecond.of(state[4]);
        var wristAngle = Radians.of(state[2]);
        var wristVelocity = RadiansPerSecond.of(state[5]);

        pivotSim.setRawRotorPosition(pivotAngle.in(Rotations) * PIVOT_GEAR_RATIO);
        pivotSim.setRotorVelocity(pivotVelocity.in(RotationsPerSecond) * PIVOT_GEAR_RATIO);
        pivotEncoderSim.setRawPosition(
                pivotAngle.in(Rotations) - PIVOT_CANCODER_OFFSET.in(Rotations));
        pivotEncoderSim.setVelocity(pivotVelocity.in(RotationsPerSecond));

        // Dynamics gives us meters. The Talon expects the rotor rotations its encoder would see.
        telescopeSim.setRawRotorPosition(extension.in(Feet) * TELESCOPE_ROTOR_ROTATIONS_PER_FOOT);
        telescopeSim.setRotorVelocity(
                extensionVelocity.in(FeetPerSecond) * TELESCOPE_ROTOR_ROTATIONS_PER_FOOT);

        wristSim.setRawRotorPosition(wristAngle.in(Rotations) * WRIST_GEAR_RATIO);
        wristSim.setRotorVelocity(wristVelocity.in(RotationsPerSecond) * WRIST_GEAR_RATIO);
        wristEncoderSim.setRawPosition(
                wristAngle.in(Rotations) - WRIST_CANCODER_OFFSET.in(Rotations));
        wristEncoderSim.setVelocity(wristVelocity.in(RotationsPerSecond));

        super.updateInputs(inputs);
    }
}
