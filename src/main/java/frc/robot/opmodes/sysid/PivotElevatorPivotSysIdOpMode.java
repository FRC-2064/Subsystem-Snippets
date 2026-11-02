package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Pivot Elevator Pivot. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Pivot Elevator Pivot", group = "SysId")
public class PivotElevatorPivotSysIdOpMode extends SysIdOpMode {
  public PivotElevatorPivotSysIdOpMode(Robot robot) {
    super(robot.pivotElevator.getPivotSysIdRoutine());
  }
}
