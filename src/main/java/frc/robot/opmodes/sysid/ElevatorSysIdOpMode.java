package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Elevator. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Elevator", group = "SysId")
public class ElevatorSysIdOpMode extends SysIdOpMode {
  public ElevatorSysIdOpMode(Robot robot) {
    super(robot.elevator.getSysIdRoutine());
  }
}
