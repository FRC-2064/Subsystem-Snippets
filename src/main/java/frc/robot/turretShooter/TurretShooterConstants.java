package frc.robot.turretShooter;

import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.*;

/** Measure the turret from the same point on the robot that we use for odometry. */
public final class TurretShooterConstants {

    public static final class Field {
        /** 2026 hub width. */
        public static final Distance HUB_WIDTH = Inches.of(47.0);

        /**
         * Blue hub center: AprilTag 26 (on the hub's near face) plus half the hub width, at the
         * field's center line, as in 2064's 2026 FieldConstants. Flip with {@code AllianceFlip} for
         * red.
         */
        public static final Translation2d BLUE_HUB =
                new Translation2d(
                        Constants.FIELD.getTagPose(26).orElseThrow().getX()
                                + HUB_WIDTH.in(Meters) / 2.0,
                        Constants.FIELD.getFieldWidth() / 2.0);
    }

    public static final class Mount {
        /** Turret axis relative to robot center (2026 ROBOT_CENTER_TO_SHOOTER translation). */
        public static final Translation2d TURRET_OFFSET =
                new Translation2d(Inches.of(-5.375), Inches.of(-1.25));

        /**
         * Height of the turret pivot above the floor, for 3D stick visualization in AdvantageScope.
         */
        public static final Distance TURRET_HEIGHT = Inches.of(18.0);

        /** Length of the 3D aim stick rendered on top of the drive base in AdvantageScope. */
        public static final Distance AIM_STICK_LENGTH = Feet.of(2.625);

        /**
         * Direction of turret angle zero relative to robot forward. This example uses 0 = robot
         * forward; 2064's 2026 turret was mounted with zero facing robot left (90 degrees).
         */
        public static final Rotation2d TURRET_ZERO = Rotation2d.ZERO;
    }

    public static final class Aiming {
        /** Pose latency compensation (2026 value). */
        public static final Time LATENCY = Seconds.of(0.06);

        /** Shoot-on-the-move: virtual target iterations and convergence. */
        public static final int ITERATIONS = 10;

        public static final Distance CONVERGENCE_TOLERANCE = Inches.of(0.394);

        /** Below this turret speed the lead is skipped (2026 value). */
        public static final LinearVelocity MIN_LEAD_SPEED = InchesPerSecond.of(1.97);

        /**
         * Turret error allowed for a shot. Looser than the turret's own goal tolerance because a
         * moving target is tracked continuously: a 2 degree error at 12 feet puts us about 5 inches
         * off center.
         */
        public static final Angle AIM_TOLERANCE = Degrees.of(2.0);
    }
}
