package frc.robot.opmodes.sysid;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/** SysId for Indexer Spindexer. See {@link SysIdOpMode} for controls. */
@Utility(name = "SysId: Indexer Spindexer", group = "SysId")
public class SpindexerSysIdOpMode extends SysIdOpMode {
  public SpindexerSysIdOpMode(Robot robot) {
    super(robot.indexer.getSpindexerSysIdRoutine());
  }
}
