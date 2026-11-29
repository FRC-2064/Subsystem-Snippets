package frc.robot;

import frc.robot.lib.AllianceFlip;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIO;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.canrange.CanRange;
import frc.robot.subsystems.canrange.CanRangeIO;
import frc.robot.subsystems.canrange.CanRangeIOPhoenix6;
import frc.robot.subsystems.canrange.CanRangeIOSim;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.climber.ClimberIO;
import frc.robot.subsystems.climber.ClimberIOSim;
import frc.robot.subsystems.climber.ClimberIOTalonFX;
import frc.robot.subsystems.doublearm.DoubleArm;
import frc.robot.subsystems.doublearm.DoubleArmIO;
import frc.robot.subsystems.doublearm.DoubleArmIOSim;
import frc.robot.subsystems.doublearm.DoubleArmIOTalonFX;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.extensionintake.IntakeExtension;
import frc.robot.subsystems.extensionintake.IntakeExtensionIO;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOSim;
import frc.robot.subsystems.extensionintake.IntakeExtensionIOTalonFX;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.indexer.IndexerIOSim;
import frc.robot.subsystems.indexer.IndexerIOTalonFX;
import frc.robot.subsystems.leds.LedIO;
import frc.robot.subsystems.leds.LedIOCANdle;
import frc.robot.subsystems.leds.LedIOSim;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.pivotelevator.PivotElevator;
import frc.robot.subsystems.pivotelevator.PivotElevatorIO;
import frc.robot.subsystems.pivotelevator.PivotElevatorIOSim;
import frc.robot.subsystems.pivotelevator.PivotElevatorIOTalonFX;
import frc.robot.subsystems.rotatingintake.IntakePivot;
import frc.robot.subsystems.rotatingintake.IntakePivotIO;
import frc.robot.subsystems.rotatingintake.IntakePivotIOSim;
import frc.robot.subsystems.rotatingintake.IntakePivotIOTalonFX;
import frc.robot.subsystems.shooter.Flywheel;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.FlywheelIOTalonFX;
import frc.robot.subsystems.shooter.Hood;
import frc.robot.subsystems.shooter.HoodIO;
import frc.robot.subsystems.shooter.HoodIOSim;
import frc.robot.subsystems.shooter.HoodIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.superstructure.Superstructure;
import frc.robot.turretshooter.TurretShooter;
import frc.robot.turretshooter.TurretShooterConstants;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

/**
 * Robot entry point. Starts AdvantageKit logging, builds every mechanism with the IO for the
 * current mode, and runs the Commands v3 scheduler.
 *
 * <p>This snippet robot carries every example mechanism at once (unique CAN IDs per bus) so they
 * can all be exercised in simulation. A season robot copies only the packages it needs. OpModes in
 * {@code frc.robot.opmodes} (and subpackages) are discovered from their annotations and receive
 * this instance in their constructor.
 */
public class Robot extends LoggedOpModeRobot {
  public final Drive drive;
  public final Vision vision;
  public final Elevator elevator;
  public final Arm arm;
  public final DoubleArm doubleArm;
  public final IntakePivot intakePivot;
  public final frc.robot.subsystems.rotatingintake.IntakeRollers rotatingIntakeRollers;
  public final IntakeExtension intakeExtension;
  public final frc.robot.subsystems.extensionintake.IntakeRollers extensionIntakeRollers;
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
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }
    Logger.start();

    var mode = Constants.CURRENT_MODE;
    // CTRE swerve is used in every mode; its state is logged as outputs (not replayed).
    drive = TunerConstants.createDrivetrain();
    vision =
        new Vision(
            drive::addVisionMeasurement,
            drive::getPose,
            drive::getYawRate,
            VisionConstants.CAMERAS,
            Vision.createIOs(VisionConstants.CAMERAS, mode, drive::getPose));
    elevator =
        new Elevator(
            switch (mode) {
              case REAL -> new ElevatorIOTalonFX();
              case SIM -> new ElevatorIOSim();
              case REPLAY -> new ElevatorIO() {};
            });
    arm =
        new Arm(
            switch (mode) {
              case REAL -> new ArmIOTalonFX();
              case SIM -> new ArmIOSim();
              case REPLAY -> new ArmIO() {};
            });
    doubleArm =
        new DoubleArm(
            switch (mode) {
              case REAL -> new DoubleArmIOTalonFX();
              case SIM -> new DoubleArmIOSim();
              case REPLAY -> new DoubleArmIO() {};
            });
    intakePivot =
        new IntakePivot(
            switch (mode) {
              case REAL -> new IntakePivotIOTalonFX();
              case SIM -> new IntakePivotIOSim();
              case REPLAY -> new IntakePivotIO() {};
            });
    rotatingIntakeRollers =
        new frc.robot.subsystems.rotatingintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.rotatingintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.rotatingintake.IntakeRollersIO() {};
            });
    intakeExtension =
        new IntakeExtension(
            switch (mode) {
              case REAL -> new IntakeExtensionIOTalonFX();
              case SIM -> new IntakeExtensionIOSim();
              case REPLAY -> new IntakeExtensionIO() {};
            });
    extensionIntakeRollers =
        new frc.robot.subsystems.extensionintake.IntakeRollers(
            switch (mode) {
              case REAL -> new frc.robot.subsystems.extensionintake.IntakeRollersIOTalonFX();
              case SIM -> new frc.robot.subsystems.extensionintake.IntakeRollersIOSim();
              case REPLAY -> new frc.robot.subsystems.extensionintake.IntakeRollersIO() {};
            });
    flywheel =
        new Flywheel(
            switch (mode) {
              case REAL -> new FlywheelIOTalonFX();
              case SIM -> new FlywheelIOSim();
              case REPLAY -> new FlywheelIO() {};
            });
    hood =
        new Hood(
            switch (mode) {
              case REAL -> new HoodIOTalonFX();
              case SIM -> new HoodIOSim();
              case REPLAY -> new HoodIO() {};
            });
    turret =
        new Turret(
            switch (mode) {
              case REAL -> new TurretIOTalonFX();
              case SIM -> new TurretIOSim();
              case REPLAY -> new TurretIO() {};
            });
    indexer =
        new Indexer(
            switch (mode) {
              case REAL -> new IndexerIOTalonFX();
              case SIM -> new IndexerIOSim();
              case REPLAY -> new IndexerIO() {};
            });
    pivotElevator =
        new PivotElevator(
            switch (mode) {
              case REAL -> new PivotElevatorIOTalonFX();
              case SIM -> new PivotElevatorIOSim();
              case REPLAY -> new PivotElevatorIO() {};
            });
    climber =
        new Climber(
            switch (mode) {
              case REAL -> new ClimberIOTalonFX();
              case SIM -> new ClimberIOSim();
              case REPLAY -> new ClimberIO() {};
            });
    canRange =
        new CanRange(
            "GamePieceSensor",
            switch (mode) {
              case REAL -> new CanRangeIOPhoenix6();
              case SIM -> new CanRangeIOSim();
              case REPLAY -> new CanRangeIO() {};
            });

    turretShooter =
        new TurretShooter(
            turret,
            flywheel,
            hood,
            indexer,
            drive::getPose,
            drive::getFieldVelocity,
            () -> AllianceFlip.apply(TurretShooterConstants.BLUE_HUB));
    superstructure = new Superstructure(intakeExtension, extensionIntakeRollers, turretShooter);
    leds =
        new Leds(
            switch (mode) {
              case REAL -> new LedIOCANdle();
              case SIM -> new LedIOSim();
              case REPLAY -> new LedIO() {};
            },
            new Leds.StatusSuppliers(
                () ->
                    climber.getState() == Climber.State.FAULT
                        || elevator.getState() == Elevator.State.FAULT
                        || turret.getState() == Turret.State.FAULT
                        || pivotElevator.getState() == PivotElevator.State.FAULT,
                () -> vision.getConnectedCameraCount() < VisionConstants.CAMERAS.size(),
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
                () -> superstructure.getDesiredState() == Superstructure.DesiredState.INTAKE));
  }

  @Override
  public void robotPeriodic() {
    // Runs mechanism periodic callbacks, polls triggers, and resumes command coroutines.
    Scheduler.getDefault().run();
  }
}
