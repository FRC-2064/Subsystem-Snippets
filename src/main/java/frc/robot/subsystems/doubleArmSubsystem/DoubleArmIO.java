package frc.robot.subsystems.doubleArmSubsystem;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.*;

/**
 * The double arm asks for joint angles and gravity feedforward whether we're in sim or on the
 * robot. In replay, we leave these methods empty and AdvantageKit fills in the inputs from the log.
 */
public interface DoubleArmIO {
    /** AdvantageKit generates DoubleArmIOInputsAutoLogged from these fields when we build. */
    @AutoLog
    class DoubleArmIOInputs {
        public boolean shoulderConnected;
        public boolean shoulderEncoderConnected;
        public boolean elbowConnected;
        public boolean elbowEncoderConnected;

        public Angle shoulderPosition = Degrees.zero();
        public AngularVelocity shoulderVelocity = DegreesPerSecond.zero();
        public Voltage shoulderAppliedVoltage = Volts.zero();
        public Current shoulderStatorCurrent = Amps.zero();
        public Current shoulderSupplyCurrent = Amps.zero();
        public Temperature shoulderTemperature = Celsius.zero();

        public Angle elbowPosition = Degrees.zero();
        public AngularVelocity elbowVelocity = DegreesPerSecond.zero();
        public Voltage elbowAppliedVoltage = Volts.zero();
        public Current elbowStatorCurrent = Amps.zero();
        public Current elbowSupplyCurrent = Amps.zero();
        public Temperature elbowTemperature = Celsius.zero();
    }

    default void updateInputs(DoubleArmIOInputs inputs) {}

    /** Move the shoulder with Motion Magic plus the gravity voltage from DoubleArmDynamics. */
    default void setShoulderPosition(Angle angle, Voltage feedforward) {}

    /** Move the elbow with Motion Magic plus the gravity voltage from DoubleArmDynamics. */
    default void setElbowPosition(Angle angle, Voltage feedforward) {}

    /** Drive the shoulder with open-loop voltage (used during SysId). */
    default void setShoulderVoltage(Voltage voltage) {}

    /** Drive the elbow with open-loop voltage (used during SysId). */
    default void setElbowVoltage(Voltage voltage) {}

    /** Stop driving both motors. */
    default void stop() {}
}
