package frc.robot.lib;

import frc.robot.Constants;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Converts blue-alliance field positions to the robot's alliance. Assumes a rotationally symmetric
 * field (2026 REBUILT), so red positions are blue positions rotated 180 degrees about the field
 * center. Defaults to blue when the Driver Station has not reported an alliance.
 */
public final class AllianceFlip {
  private AllianceFlip() {}

  public static boolean shouldFlip() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  public static Translation2d apply(Translation2d translation) {
    if (!shouldFlip()) {
      return translation;
    }
    return new Translation2d(
        Constants.FIELD.getFieldLength() - translation.getX(),
        Constants.FIELD.getFieldWidth() - translation.getY());
  }

  public static Rotation2d apply(Rotation2d rotation) {
    return shouldFlip() ? rotation.plus(Rotation2d.PI) : rotation;
  }

  public static Pose2d apply(Pose2d pose) {
    return shouldFlip()
        ? new Pose2d(apply(pose.getTranslation()), apply(pose.getRotation()))
        : pose;
  }
}
