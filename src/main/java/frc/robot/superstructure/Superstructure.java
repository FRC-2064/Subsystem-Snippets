package frc.robot.superstructure;

import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeRollers;
import frc.robot.turretshooter.TurretShooter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/**
 * 2026 REBUILT superstructure, same DesiredState → State pattern as 2064's 2026 code.
 *
 * <p>Shooting is delegated to the {@link TurretShooter}, which aims (including shoot-on-the-move),
 * spins up, and only feeds the indexer when everything is on target. Goals are set only when the
 * state changes.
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

  private DesiredState desiredState = DesiredState.IDLE;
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

  public boolean isReadyToShoot() {
    return turretShooter.isReady();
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

  private void periodic() {
    State next =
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

    Logger.recordOutput("Superstructure/DesiredState", desiredState);
    Logger.recordOutput("Superstructure/State", state);
    Logger.recordOutput("Superstructure/ReadyToShoot", isReadyToShoot());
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
        // Keep the intake pulling fuel toward the indexer while shooting (2026 behaviour),
        // clearing any latched piece state so rollers keep running and future intaking works.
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
