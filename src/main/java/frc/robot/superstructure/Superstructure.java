package frc.robot.superstructure;

import frc.robot.subsystems.extensionIntakeSubsystem.IntakeExtension;
import frc.robot.subsystems.extensionIntakeSubsystem.IntakeRollers;
import frc.robot.turretShooter.TurretShooter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

/**
 * Intaking means extending the intake and running the rollers. We can ask for both from a button or
 * an auto by requesting INTAKE.
 */
public class Superstructure implements Mechanism {
    public enum DesiredState {
        IDLE,
        INTAKE,
        SHOOT,
        OUTTAKE
    }

    public enum State {
        IDLING,
        INTAKING,
        SHOOTING,
        OUTTAKING
    }

    private final IntakeExtension extension;
    private final IntakeRollers rollers;
    private final TurretShooter turretShooter;

    @AutoLogOutput(key = "Superstructure/DesiredState")
    private DesiredState desiredState = DesiredState.IDLE;

    @AutoLogOutput(key = "Superstructure/State")
    private State state = null;

    public Superstructure(
            IntakeExtension extension, IntakeRollers rollers, TurretShooter turretShooter) {
        this.extension = extension;
        this.rollers = rollers;
        this.turretShooter = turretShooter;
        getRegisteredScheduler().addPeriodic(this::periodic);
    }

    public void setDesiredState(DesiredState desired) {
        desiredState = desired;
    }

    public DesiredState getDesiredState() {
        return desiredState;
    }

    public State getState() {
        return state;
    }

    @AutoLogOutput(key = "Superstructure/ReadyToShoot")
    public boolean isReadyToShoot() {
        return turretShooter.isReady();
    }

    // BINDINGS

    public void bindWhileHeld(Trigger button, DesiredState desired) {
        button.whileTrue(request(desired));
    }

    /** Requests a state while the command runs, then returns to IDLE. */
    public Command request(DesiredState desired) {
        return run(coroutine -> {
                    setDesiredState(desired);
                    coroutine.park();
                })
                .whenExited(() -> setDesiredState(DesiredState.IDLE))
                .named("Superstructure " + desired);
    }

    // STATE MACHINE

    private void periodic() {
        var next =
                switch (desiredState) {
                    case IDLE -> State.IDLING;
                    case INTAKE -> State.INTAKING;
                    case SHOOT -> State.SHOOTING;
                    case OUTTAKE -> State.OUTTAKING;
                };
        if (next != state) {
            enter(next);
            state = next;
        }
    }

    /** Sets every mechanism's goal for a state. Runs once per transition. */
    private void enter(State next) {
        switch (next) {
            case IDLING -> {
                extension.setGoal(IntakeExtension.Goal.STOW);
                rollers.setGoal(IntakeRollers.Goal.IDLE);
                turretShooter.setRequest(TurretShooter.Request.IDLE);
            }
            case INTAKING -> {
                extension.setGoal(IntakeExtension.Goal.INTAKE);
                rollers.setGoal(IntakeRollers.Goal.INTAKE);
                turretShooter.setRequest(TurretShooter.Request.IDLE);
            }
            case SHOOTING -> {
                // INTAKE stops when we have a piece. FEED keeps the rollers running while we shoot.
                extension.setGoal(IntakeExtension.Goal.STOW);
                rollers.setGoal(IntakeRollers.Goal.FEED);
                turretShooter.setRequest(TurretShooter.Request.SHOOT);
            }
            case OUTTAKING -> {
                extension.setGoal(IntakeExtension.Goal.INTAKE);
                rollers.setGoal(IntakeRollers.Goal.EJECT);
                turretShooter.setRequest(TurretShooter.Request.IDLE);
            }
        }
    }
}
