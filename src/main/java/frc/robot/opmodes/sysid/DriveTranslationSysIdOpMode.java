package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Drive Translation. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Drive Translation", group = "SysId")
public class DriveTranslationSysIdOpMode extends CtreSysIdOpMode {
  public DriveTranslationSysIdOpMode(Robot robot) {
    super(robot.drive.getTranslationSysIdRoutine());
  }
}
