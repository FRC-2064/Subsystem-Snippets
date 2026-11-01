package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Rotating Intake Rollers. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Rotating Intake Rollers", group = "SysId")
public class RotatingIntakeRollersSysIdOpMode extends SysIdOpMode {
  public RotatingIntakeRollersSysIdOpMode(Robot robot) {
    super(robot.rotatingIntakeRollers.getSysIdRoutine());
  }
}
