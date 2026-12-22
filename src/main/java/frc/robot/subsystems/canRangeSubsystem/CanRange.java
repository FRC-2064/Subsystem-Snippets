package frc.robot.subsystems.canRangeSubsystem;

import static frc.robot.subsystems.canRangeSubsystem.CanRangeConstants.Detection.DETECT_DEBOUNCE;
import static frc.robot.subsystems.canRangeSubsystem.CanRangeConstants.Simulation.*;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.signals.MeasurementHealthValue;
import frc.robot.Constants.Mode;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;

/**
 * A piece can bounce around in the intake. We wait for a consistent reading before telling the rest
 * of the robot we have one.
 */
public class CanRange {
    private final String name;
    private final CanRangeIO io;
    private final CanRangeIOInputsAutoLogged inputs = new CanRangeIOInputsAutoLogged();
    private final Debouncer detectDebouncer =
            new Debouncer(DETECT_DEBOUNCE.in(Seconds), DebounceType.BOTH);
    private final Alert disconnectedAlert;

    @AutoLogOutput(key = "{name}/Detected")
    private boolean detected = false;

    /** Name each sensor after what it sees so we can tell them apart in the log. */
    public static CanRange create(Mode mode, String name) {
        return switch (mode) {
            case REAL -> new CanRange(name, new CanRangeIOPhoenix6());
            case SIM -> new CanRange(name, new CanRangeIOSim());
            case REPLAY -> new CanRange(name, new CanRangeIO() {});
        };
    }

    public CanRange(CanRangeIO io) {
        this("CanRange", io);
    }

    public CanRange(String name, CanRangeIO io) {
        this.name = name;
        this.io = io;
        this.disconnectedAlert =
                new Alert(
                        "canrange-disconnected-" + name,
                        name + " CANrange sensor disconnected.",
                        Alert.Level.MEDIUM);
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /** Debounced game-piece / object detection (false if the sensor is disconnected). */
    public boolean isDetected() {
        return detected;
    }

    /** Latest measured distance to the target. */
    public Distance getDistance() {
        return inputs.distance;
    }

    public boolean isConnected() {
        return inputs.connected;
    }

    @AutoLogOutput(key = "{name}/Healthy")
    public boolean isHealthy() {
        return inputs.connected && inputs.health != MeasurementHealthValue.Bad;
    }

    /** Commands v3 trigger that fires when a game piece is detected. */
    public Trigger detectedTrigger() {
        return new Trigger(this::isDetected);
    }

    /** Hold the button to put a game piece in front of the simulated sensor. */
    public void bindSimulatedPiece(Trigger button) {
        button.whileTrue(
                Command.noRequirements(
                                c -> {
                                    setSimulatedDistance(SIM_PIECE_DISTANCE);
                                    c.park();
                                })
                        .whenExited(() -> setSimulatedDistance(SIM_EMPTY_DISTANCE))
                        .named(name + " Simulate Piece"));
    }

    /** Sets the simulated distance (useful for sim tests or injecting game pieces). */
    public void setSimulatedDistance(Distance distance) {
        io.setSimulatedDistance(distance);
    }

    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(name, inputs);

        disconnectedAlert.set(!inputs.connected);
        // Debounce a bouncing piece, but clear detection immediately if we lose the sensor.
        var stable = detectDebouncer.calculate(inputs.connected && inputs.hardwareDetected);
        detected = inputs.connected && stable;
    }
}
