package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Arm. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Arm", group = "SysId")
public class ArmSysIdOpMode extends SysIdOpMode {
  public ArmSysIdOpMode(Robot robot) {
    super(robot.arm.getSysIdRoutine());
  }
}
