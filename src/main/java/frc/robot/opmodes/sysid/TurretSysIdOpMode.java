package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Turret. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Turret", group = "SysId")
public class TurretSysIdOpMode extends SysIdOpMode {
  public TurretSysIdOpMode(Robot robot) {
    super(robot.turret.getSysIdRoutine());
  }
}
