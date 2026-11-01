package frc.robot.superstructure;

import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeRollers;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShotMap;
import frc.robot.subsystems.turret.Turret;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/**
 * 2026 REBUILT superstructure, same DesiredState → State pattern as 2064's 2026 code.
 *
 * <p>Differences from 2026: mechanism goals are set only when the state changes (the mechanisms
 * hold them and only talk to their motors when something changes), readiness comes from the
 * mechanisms' own state machines, and feeding stays latched while the driver holds SHOOT so a
 * flywheel dip after each shot does not stutter the feed.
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
    SHOOTING_SPINUP,
    SHOOTING_FEED,
    OUTTAKING
  }

  private final IntakeExtension extension;
  private final IntakeRollers rollers;
  private final Flywheel flywheel;
  private final Hood hood;
  private final Turret turret;

  private DesiredState desiredState = DesiredState.IDLE;
  private State state = null;

  /**
   * @param targetDistance distance from the shooter to the target (from pose estimation)
   * @param targetDirection robot-relative direction to the target
   * @param robotYawRate robot angular velocity, counter-clockwise positive
   */
  public Superstructure(
      IntakeExtension extension,
      IntakeRollers rollers,
      Flywheel flywheel,
      Hood hood,
      Turret turret,
      Supplier<Distance> targetDistance,
      Supplier<Rotation2d> targetDirection,
      Supplier<AngularVelocity> robotYawRate) {
    this.extension = extension;
    this.rollers = rollers;
    this.flywheel = flywheel;
    this.hood = hood;
    this.turret = turret;

    ShotMap shotMap = ShooterConstants.SHOT_MAP;
    flywheel.setTrackingSupplier(() -> shotMap.get(targetDistance.get()).flywheelSpeed());
    hood.setTrackingSupplier(() -> shotMap.get(targetDistance.get()).hoodAngle());
    turret.setTrackingSupplier(targetDirection, robotYawRate);
    // The turret always tracks the target, like the 2026 AUTO turret mode.
    turret.setGoal(Turret.Goal.TRACKING);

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
    return flywheel.atSpeed() && hood.atGoal() && turret.atGoal();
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
          case OUTTAKE -> State.OUTTAKING;
          case SHOOT ->
              state == State.SHOOTING_FEED || isReadyToShoot()
                  ? State.SHOOTING_FEED
                  : State.SHOOTING_SPINUP;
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
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case INTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case OUTTAKING -> {
        extension.setGoal(IntakeExtension.Goal.INTAKE);
        rollers.setGoal(IntakeRollers.Goal.EJECT);
        flywheel.setGoal(Flywheel.Goal.IDLE);
        hood.setGoal(Hood.Goal.STOW);
      }
      case SHOOTING_SPINUP -> {
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.IDLE);
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
      }
      case SHOOTING_FEED -> {
        // No indexer snippet: the intake rollers stand in for the 2026 indexer/kicker feed.
        extension.setGoal(IntakeExtension.Goal.STOW);
        rollers.setGoal(IntakeRollers.Goal.INTAKE);
        flywheel.setGoal(Flywheel.Goal.TRACKING);
        hood.setGoal(Hood.Goal.TRACKING);
      }
    }
  }
}
