package frc.robot.subsystems.pivotElevatorSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The pivoting elevator asks for pivot angle, telescope extension and wrist angle whether we're in
 * sim or on the robot. In replay, we leave these methods empty and AdvantageKit fills in the inputs
 * from the log.
 */
public interface PivotElevatorIO {
    /** AdvantageKit generates PivotElevatorIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class PivotElevatorIOInputs {
        public boolean pivotLeaderConnected;
        public boolean pivotFollowerConnected;
        public boolean pivotEncoderConnected;
        public boolean telescopeLeaderConnected;
        public boolean telescopeFollowerConnected;
        public boolean wristConnected;
        public boolean wristEncoderConnected;

        /** True when the telescope leader rebooted since the last loop, so we must rehome. */
        public boolean telescopeReset;

        public Angle pivotPosition = Degrees.zero();
        public AngularVelocity pivotVelocity = DegreesPerSecond.zero();
        public Voltage pivotAppliedVoltage = Volts.zero();
        public Current pivotStatorCurrent = Amps.zero();
        public Temperature pivotTemperature = Celsius.zero();

        public Distance telescopePosition = Feet.zero();
        public LinearVelocity telescopeVelocity = FeetPerSecond.zero();
        public Voltage telescopeAppliedVoltage = Volts.zero();
        public Current telescopeStatorCurrent = Amps.zero();
        public Temperature telescopeTemperature = Celsius.zero();

        public Angle wristPosition = Degrees.zero();
        public AngularVelocity wristVelocity = DegreesPerSecond.zero();
        public Voltage wristAppliedVoltage = Volts.zero();
        public Current wristStatorCurrent = Amps.zero();
        public Temperature wristTemperature = Celsius.zero();
    }

    default void updateInputs(PivotElevatorIOInputs inputs) {}

    /** Move the pivot with Motion Magic plus gravity feedforward from PivotElevatorDynamics. */
    default void setPivotPosition(Angle angle, Voltage feedforward) {}

    /** Move the telescope with Motion Magic plus gravity feedforward from PivotElevatorDynamics. */
    default void setTelescopePosition(Distance extension, Voltage feedforward) {}

    /** Move the wrist with Motion Magic plus gravity feedforward from PivotElevatorDynamics. */
    default void setWristPosition(Angle angle, Voltage feedforward) {}

    /** Drive the pivot with open-loop voltage (used during SysId). */
    default void setPivotVoltage(Voltage voltage) {}

    /**
     * We only ignore the telescope soft limits while homing, since we don't know our length yet.
     */
    default void setTelescopeVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

    /** Drive the wrist with open-loop voltage (used during SysId). */
    default void setWristVoltage(Voltage voltage) {}

    /** Change the telescope encoder reading without moving it. Return true if the reset worked. */
    default boolean resetTelescopePosition(Distance extension) {
        return true;
    }

    /** Stop driving all motors (brake mode holds them). */
    default void stop() {}
}
