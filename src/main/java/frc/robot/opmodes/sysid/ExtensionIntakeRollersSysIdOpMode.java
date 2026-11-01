package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Extension Intake Rollers. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Extension Intake Rollers", group = "SysId")
public class ExtensionIntakeRollersSysIdOpMode extends SysIdOpMode {
  public ExtensionIntakeRollersSysIdOpMode(Robot robot) {
    super(robot.extensionIntakeRollers.getSysIdRoutine());
  }
}
