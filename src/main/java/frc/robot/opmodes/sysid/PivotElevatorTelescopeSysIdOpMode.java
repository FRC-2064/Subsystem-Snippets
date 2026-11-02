package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Pivot Elevator Telescope. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Pivot Elevator Telescope", group = "SysId")
public class PivotElevatorTelescopeSysIdOpMode extends SysIdOpMode {
  public PivotElevatorTelescopeSysIdOpMode(Robot robot) {
    super(robot.pivotElevator.getTelescopeSysIdRoutine());
  }
}
