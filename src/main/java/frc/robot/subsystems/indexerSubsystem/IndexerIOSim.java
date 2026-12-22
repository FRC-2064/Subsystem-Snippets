package frc.robot.subsystems.indexerSubsystem;

import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Geometry.*;
import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Motors.*;
import static frc.robot.subsystems.indexerSubsystem.IndexerConstants.Simulation.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

/**
 * We simulate the spindexer and kicker with separate WPILib motor models and feed their rotor
 * positions and velocities back into the simulated Talons.
 */
public class IndexerIOSim extends IndexerIOTalonFX {
    private final DCMotorSim spindexerPhysics =
            new DCMotorSim(
                    Models.singleJointedArmFromPhysicalConstants(
                            SPINDEXER_SIM_MOTOR,
                            SPINDEXER_SIM_MOI.in(KilogramSquareMeters),
                            SPINDEXER_GEAR_RATIO),
                    SPINDEXER_SIM_MOTOR);
    private final DCMotorSim kickerPhysics =
            new DCMotorSim(
                    Models.singleJointedArmFromPhysicalConstants(
                            KICKER_SIM_MOTORS,
                            KICKER_SIM_MOI.in(KilogramSquareMeters),
                            KICKER_GEAR_RATIO),
                    KICKER_SIM_MOTORS);
    private final TalonFXSimState spindexerSim = spindexer.getSimState();
    private final TalonFXSimState kickerSim = kickerLeader.getSimState();
    private final TalonFXSimState kickerFollowerSim = kickerFollower.getSimState();

    public IndexerIOSim() {
        spindexerSim.Orientation =
                SPINDEXER_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        kickerSim.Orientation =
                KICKER_INVERTED
                        ? ChassisReference.Clockwise_Positive
                        : ChassisReference.CounterClockwise_Positive;
        spindexerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        kickerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        kickerFollowerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        var battery = RobotController.getBatteryVoltage();
        var dt = Constants.LOOP_PERIOD.in(Seconds);
        spindexerSim.setSupplyVoltage(battery);
        kickerSim.setSupplyVoltage(battery);
        kickerFollowerSim.setSupplyVoltage(battery);

        spindexerPhysics.setInputVoltage(spindexerSim.getMotorVoltage());
        spindexerPhysics.update(dt);
        kickerPhysics.setInputVoltage(kickerSim.getMotorVoltage());
        kickerPhysics.update(dt);

        spindexerSim.setRawRotorPosition(
                Radians.of(spindexerPhysics.getAngularPosition()).in(Rotations)
                        * SPINDEXER_GEAR_RATIO);
        spindexerSim.setRotorVelocity(
                RadiansPerSecond.of(spindexerPhysics.getAngularVelocity()).in(RotationsPerSecond)
                        * SPINDEXER_GEAR_RATIO);
        kickerSim.setRawRotorPosition(
                Radians.of(kickerPhysics.getAngularPosition()).in(Rotations) * KICKER_GEAR_RATIO);
        kickerSim.setRotorVelocity(
                RadiansPerSecond.of(kickerPhysics.getAngularVelocity()).in(RotationsPerSecond)
                        * KICKER_GEAR_RATIO);

        super.updateInputs(inputs);
    }
}
