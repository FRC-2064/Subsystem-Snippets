package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Flywheel. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Flywheel", group = "SysId")
public class FlywheelSysIdOpMode extends SysIdOpMode {
  public FlywheelSysIdOpMode(Robot robot) {
    super(robot.flywheel.getSysIdRoutine());
  }
}
