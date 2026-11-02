package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Drive Rotation. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Drive Rotation", group = "SysId")
public class DriveRotationSysIdOpMode extends CtreSysIdOpMode {
  public DriveRotationSysIdOpMode(Robot robot) {
    super(robot.drive.getRotationSysIdRoutine());
  }
}
