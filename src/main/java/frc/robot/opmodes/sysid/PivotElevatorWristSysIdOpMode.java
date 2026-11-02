package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Pivot Elevator Wrist. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Pivot Elevator Wrist", group = "SysId")
public class PivotElevatorWristSysIdOpMode extends SysIdOpMode {
  public PivotElevatorWristSysIdOpMode(Robot robot) {
    super(robot.pivotElevator.getWristSysIdRoutine());
  }
}
