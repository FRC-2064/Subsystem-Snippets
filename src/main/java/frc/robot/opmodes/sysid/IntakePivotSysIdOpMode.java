package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Intake Pivot. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Intake Pivot", group = "SysId")
public class IntakePivotSysIdOpMode extends SysIdOpMode {
  public IntakePivotSysIdOpMode(Robot robot) {
    super(robot.intakePivot.getSysIdRoutine());
  }
}
