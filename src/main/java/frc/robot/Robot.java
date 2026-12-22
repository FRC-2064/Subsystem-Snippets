package frc.robot;

import static frc.robot.subsystems.visionSubsystem.VisionConstants.Cameras.CAMERAS;
import static frc.robot.turretShooter.TurretShooterConstants.Field.BLUE_HUB;

import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.armSubsystem.Arm;
import frc.robot.subsystems.canRangeSubsystem.CanRange;
import frc.robot.subsystems.climberSubsystem.Climber;
import frc.robot.subsystems.doubleArmSubsystem.DoubleArm;
import frc.robot.subsystems.driveSubsystem.Drive;
import frc.robot.subsystems.elevatorSubsystem.Elevator;
import frc.robot.subsystems.extensionIntakeSubsystem.IntakeExtension;
import frc.robot.subsystems.indexerSubsystem.Indexer;
import frc.robot.subsystems.ledsSubsystem.Leds;
import frc.robot.subsystems.pivotElevatorSubsystem.PivotElevator;
import frc.robot.subsystems.rotatingIntakeSubsystem.IntakePivot;
import frc.robot.subsystems.shooterSubsystem.Flywheel;
import frc.robot.subsystems.shooterSubsystem.Hood;
import frc.robot.subsystems.turretSubsystem.Turret;
import frc.robot.subsystems.visionSubsystem.Vision;
import frc.robot.superstructure.Superstructure;
import frc.robot.turretShooter.TurretShooter;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

/**
 * We make one of each mechanism so we can try them out in sim. When we start a season project, we
 * only need to bring over the ones on the robot.
 */
public class Robot extends LoggedOpModeRobot {
    public final Drive drive;
    public final Vision vision;
    public final Elevator elevator;
    public final Arm arm;
    public final DoubleArm doubleArm;
    public final IntakePivot intakePivot;
    public final frc.robot.subsystems.rotatingIntakeSubsystem.IntakeRollers rotatingIntakeRollers;
    public final IntakeExtension intakeExtension;
    public final frc.robot.subsystems.extensionIntakeSubsystem.IntakeRollers extensionIntakeRollers;
    public final Flywheel flywheel;
    public final Hood hood;
    public final Turret turret;
    public final Indexer indexer;
    public final TurretShooter turretShooter;
    public final PivotElevator pivotElevator;
    public final Climber climber;
    public final CanRange canRange;
    public final Leds leds;
    public final Superstructure superstructure;

    public Robot() {
        startLogging();

        var mode = Constants.CURRENT_MODE;
        // CTRE runs swerve odometry. We log its pose as an output in all three modes.
        drive = Drive.create();
        vision = Vision.create(mode, drive);

        elevator = Elevator.create(mode);
        pivotElevator = PivotElevator.create(mode);
        arm = Arm.create(mode);
        doubleArm = DoubleArm.create(mode);
        climber = Climber.create(mode);
        canRange = CanRange.create(mode, "GamePieceSensor");

        // Each intake has its own rollers so we can copy either package by itself.
        intakePivot = IntakePivot.create(mode);
        rotatingIntakeRollers =
                frc.robot.subsystems.rotatingIntakeSubsystem.IntakeRollers.create(mode);
        intakeExtension = IntakeExtension.create(mode);
        extensionIntakeRollers =
                frc.robot.subsystems.extensionIntakeSubsystem.IntakeRollers.create(mode);

        flywheel = Flywheel.create(mode);
        hood = Hood.create(mode);
        turret = Turret.create(mode);
        indexer = Indexer.create(mode);

        turretShooter =
                new TurretShooter(
                        turret,
                        flywheel,
                        hood,
                        indexer,
                        drive::getPose,
                        drive::getFieldVelocity,
                        () -> AllianceFlip.apply(BLUE_HUB));
        superstructure = new Superstructure(intakeExtension, extensionIntakeRollers, turretShooter);
        leds = Leds.create(mode, ledStatus());
    }

    // The LED code only needs the answers to these questions. It doesn't need a copy of
    // every mechanism we might put on the robot.
    private Leds.StatusSuppliers ledStatus() {
        return new Leds.StatusSuppliers(
                () ->
                        climber.getState() == Climber.State.FAULT
                                || elevator.getState() == Elevator.State.FAULT
                                || turret.getState() == Turret.State.FAULT
                                || pivotElevator.getState() == PivotElevator.State.FAULT,
                () -> vision.getConnectedCameraCount() < CAMERAS.size(),
                climber::isClimbed,
                () ->
                        climber.getState() == Climber.State.CLIMBING
                                || climber.getState() == Climber.State.DEPLOYING,
                turretShooter::isReady,
                () -> turretShooter.getState() == TurretShooter.State.AIMING,
                () ->
                        canRange.isDetected()
                                || extensionIntakeRollers.hasGamePiece()
                                || rotatingIntakeRollers.hasGamePiece(),
                () -> superstructure.getDesiredState() == Superstructure.DesiredState.INTAKE);
    }

    private void startLogging() {
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        switch (Constants.CURRENT_MODE) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                setUseTiming(false);
                var logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
            }
        }
        Logger.start();
    }

    @Override
    public void robotPeriodic() {
        // Runs mechanism periodic callbacks, polls triggers, and resumes command coroutines.
        Scheduler.getDefault().run();
    }
}
