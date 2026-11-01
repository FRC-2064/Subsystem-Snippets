package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Double Arm Elbow. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Double Arm Elbow", group = "SysId")
public class DoubleArmElbowSysIdOpMode extends SysIdOpMode {
  public DoubleArmElbowSysIdOpMode(Robot robot) {
    super(robot.doubleArm.getElbowSysIdRoutine());
  }
}
