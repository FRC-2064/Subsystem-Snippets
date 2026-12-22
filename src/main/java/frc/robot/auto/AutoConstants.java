package frc.robot.auto;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.*;

/**
 * Compare Auto/TargetPose and Drive/Pose in AdvantageScope to see how closely we followed the path.
 */
public final class AutoConstants {

    public static final class Gains {
        /** Translation (X and Y) feedback gains on top of Choreo velocity + force feedforwards. */
        public static final double TRANSLATION_P = 5.0;

        public static final double TRANSLATION_I = 0.0;
        public static final double TRANSLATION_D = 0.0;

        // Choreo already tells us how fast to turn. P corrects the heading error.
        public static final double HEADING_P = 5.0;

        public static final double HEADING_I = 0.0;
        public static final double HEADING_D = 0.0;
    }

    public static final class Path {
        /**
         * When true, applies Choreo's per-module X/Y wheel force feedforwards to CTRE's {@code
         * ApplyFieldVelocity} request for sharper acceleration tracking.
         */
        public static final boolean USE_WHEEL_FORCE_FEEDFORWARDS = true;

        /** Final pose tolerances when settling at the end of a trajectory. */
        public static final Distance FINAL_TRANSLATION_TOLERANCE = Inches.of(1.575);

        public static final Angle FINAL_HEADING_TOLERANCE = Degrees.of(2.5);

        /**
         * Maximum extra time spent holding the final pose after {@code totalTime} when stopping.
         */
        public static final Time SETTLE_TIMEOUT = Milliseconds.of(300.0);
    }

    public static final class Lineup {
        // We use a REEFSCAPE offset with the two hub faces nearest the ends of our example path.
        public static final int BLUE_TAG = 26;
        public static final int RED_TAG = 10;
        public static final Time LINEUP_TIMEOUT = Seconds.of(3);
    }
}
