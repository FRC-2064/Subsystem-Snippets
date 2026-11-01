package frc.robot.lib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;

/**
 * Detects a stall: stator current above a threshold while the mechanism is barely moving, held for
 * a debounce time. Used for current-based homing, jam detection, and game piece detection.
 */
public final class StallDetector {
  private final Current currentThreshold;
  private final Debouncer debouncer;

  public StallDetector(Current currentThreshold, Time debounceTime) {
    this.currentThreshold = currentThreshold;
    this.debouncer = new Debouncer(debounceTime.in(Seconds));
  }

  /**
   * @param statorCurrent measured stator current (either sign)
   * @param barelyMoving whether the mechanism speed is below the caller's stall speed
   * @return true once the stall condition has held for the debounce time
   */
  public boolean update(Current statorCurrent, boolean barelyMoving) {
    return debouncer.calculate(
        statorCurrent.abs(Amps) >= currentThreshold.in(Amps) && barelyMoving);
  }

  /** Clears the debounce so a new detection must hold for the full time. */
  public void reset() {
    debouncer.calculate(false);
  }
}
