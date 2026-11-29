package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Climber. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Climber", group = "SysId")
public class ClimberSysIdOpMode extends SysIdOpMode {
  public ClimberSysIdOpMode(Robot robot) {
    super(robot.climber.getSysIdRoutine());
  }
}
