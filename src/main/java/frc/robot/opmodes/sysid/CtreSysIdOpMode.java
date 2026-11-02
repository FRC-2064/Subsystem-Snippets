package frc.robot.opmodes.sysid;

import com.ctre.phoenix6.SignalLogger;
import frc.robot.lib.SysIdRoutine;

/**
 * SysId OpMode for CTRE swerve routines: also starts CTRE's SignalLogger so the motor data needed
 * by the SysId tool is captured in a hoot log (convert it to wpilog in Tuner X).
 */
public abstract class CtreSysIdOpMode extends SysIdOpMode {
  protected CtreSysIdOpMode(SysIdRoutine routine) {
    super(routine);
  }

  @Override
  public void start() {
    SignalLogger.start();
  }

  @Override
  public void end() {
    SignalLogger.stop();
  }
}
