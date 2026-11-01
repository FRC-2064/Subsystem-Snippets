package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Hood. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Hood", group = "SysId")
public class HoodSysIdOpMode extends SysIdOpMode {
  public HoodSysIdOpMode(Robot robot) {
    super(robot.hood.getSysIdRoutine());
  }
}
