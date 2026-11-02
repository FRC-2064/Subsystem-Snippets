package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Indexer Kicker. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Indexer Kicker", group = "SysId")
public class KickerSysIdOpMode extends SysIdOpMode {
  public KickerSysIdOpMode(Robot robot) {
    super(robot.indexer.getKickerSysIdRoutine());
  }
}
