package frc.robot.lib;

import static org.wpilib.units.Units.Rotations;

import java.util.Optional;
import org.wpilib.units.measure.Angle;

/**
 * Absolute mechanism angle from two absolute encoders geared at different ratios (the "Chinese
 * Remainder Theorem" trick).
 *
 * <p>Every mechanism angle in range that agrees with encoder A is tried; the one whose predicted
 * encoder B reading is closest to the measured value wins. The result is rejected when the best
 * match is worse than the tolerance, or when a second candidate is also within tolerance
 * (ambiguous). Ratios are encoder rotations per mechanism rotation and must be positive; fix
 * direction with each CANcoder's SensorDirection.
 *
 * <p>Example: 13T and 14T encoder gears on an 80T drive gear give ratios 80/13 and 80/14. The pair
 * of readings repeats every 2.275 mechanism rotations, and adjacent candidates differ by 0.071
 * encoder B rotations, so the match tolerance must stay well under 0.035 rotations.
 */
public final class CrtSolver {
  /**
   * @param ratioA encoder A rotations per mechanism rotation
   * @param ratioB encoder B rotations per mechanism rotation
   * @param min lowest reachable mechanism angle
   * @param max highest reachable mechanism angle
   * @param matchTolerance largest allowed encoder B error, in encoder B rotations
   */
  public record Config(double ratioA, double ratioB, Angle min, Angle max, Angle matchTolerance) {}

  private CrtSolver() {}

  /**
   * @param absA encoder A absolute position with its offset applied (any wrap convention)
   * @param absB encoder B absolute position with its offset applied (any wrap convention)
   * @return the mechanism angle, or empty if there is no unique match
   */
  public static Optional<Angle> solve(Config config, Angle absA, Angle absB) {
    double a = wrap01(absA.in(Rotations));
    double b = wrap01(absB.in(Rotations));
    double minRot = config.min().in(Rotations);
    double maxRot = config.max().in(Rotations);
    double tolerance = config.matchTolerance().in(Rotations);

    // At mechanism angle (a + k) / ratioA, encoder A has turned a + k rotations.
    int kMin = (int) Math.floor(minRot * config.ratioA() - a);
    int kMax = (int) Math.ceil(maxRot * config.ratioA() - a);

    double bestError = Double.POSITIVE_INFINITY;
    double secondError = Double.POSITIVE_INFINITY;
    double bestAngle = 0.0;
    for (int k = kMin; k <= kMax; k++) {
      double angle = (a + k) / config.ratioA();
      if (angle < minRot || angle > maxRot) {
        continue;
      }
      double error = circularError(wrap01(angle * config.ratioB()), b);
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
    double difference = Math.abs(x - y);
    return Math.min(difference, 1.0 - difference);
  }
}
