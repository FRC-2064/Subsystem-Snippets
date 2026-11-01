package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Double Arm Shoulder. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Double Arm Shoulder", group = "SysId")
public class DoubleArmShoulderSysIdOpMode extends SysIdOpMode {
  public DoubleArmShoulderSysIdOpMode(Robot robot) {
    super(robot.doubleArm.getShoulderSysIdRoutine());
  }
}
