package frc.robot.lib;

import static org.wpilib.units.Units.Rotations;

import java.util.Optional;
import org.wpilib.units.measure.Angle;

/**
 * One absolute encoder repeats after a turn. By gearing a second encoder differently we can tell
 * which turn we are on. We only trust the result if exactly one angle matches both readings.
 */
public final class CrtSolver {
    /**
     * @param ratioA encoder A rotations per mechanism rotation
     * @param ratioB encoder B rotations per mechanism rotation
     * @param min lowest reachable mechanism angle
     * @param max highest reachable mechanism angle
     * @param matchTolerance largest allowed encoder B error, in encoder B rotations
     */
    public record Config(
            double ratioA, double ratioB, Angle min, Angle max, Angle matchTolerance) {}

    private CrtSolver() {}

    /**
     * @param absA encoder A absolute position with its offset applied (any wrap convention)
     * @param absB encoder B absolute position with its offset applied (any wrap convention)
     * @return the mechanism angle, or empty if there is no unique match
     */
    public static Optional<Angle> solve(Config config, Angle absA, Angle absB) {
        var a = wrap01(absA.in(Rotations));
        var b = wrap01(absB.in(Rotations));
        var minRot = config.min().in(Rotations);
        var maxRot = config.max().in(Rotations);
        var tolerance = config.matchTolerance().in(Rotations);

        // At mechanism angle (a + k) / ratioA, encoder A has turned a + k rotations.
        var kMin = (int) Math.floor(minRot * config.ratioA() - a);
        var kMax = (int) Math.ceil(maxRot * config.ratioA() - a);

        var bestError = Double.POSITIVE_INFINITY;
        var secondError = Double.POSITIVE_INFINITY;
        var bestAngle = 0.0;
        for (int k = kMin; k <= kMax; k++) {
            var angle = (a + k) / config.ratioA();
            if (angle < minRot || angle > maxRot) {
                continue;
            }
            var error = circularError(wrap01(angle * config.ratioB()), b);
            if (error < bestError) {
                secondError = bestError;
                bestError = error;
                bestAngle = angle;
            } else if (error < secondError) {
                secondError = error;
            }
        }

        if (bestError > tolerance || secondError <= tolerance) {
            return Optional.empty();
        }
        return Optional.of(Rotations.of(bestAngle));
    }

    private static double wrap01(double rotations) {
        return rotations - Math.floor(rotations);
    }

    private static double circularError(double x, double y) {
        var difference = Math.abs(x - y);
        return Math.min(difference, 1.0 - difference);
    }
}
