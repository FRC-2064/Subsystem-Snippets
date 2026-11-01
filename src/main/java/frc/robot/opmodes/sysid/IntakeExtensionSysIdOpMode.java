package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Intake Extension. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Intake Extension", group = "SysId")
public class IntakeExtensionSysIdOpMode extends SysIdOpMode {
  public IntakeExtensionSysIdOpMode(Robot robot) {
    super(robot.intakeExtension.getSysIdRoutine());
  }
}
