package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Drive Steer. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Drive Steer", group = "SysId")
public class DriveSteerSysIdOpMode extends CtreSysIdOpMode {
  public DriveSteerSysIdOpMode(Robot robot) {
    super(robot.drive.getSteerSysIdRoutine());
  }
}
