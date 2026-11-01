package frc.robot.lib;

import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * Sends control requests to a TalonFX only when they change.
 *
 * <p>Phoenix 6 re-sends the last control request in the background at the request's UpdateFreqHz
 * (100 Hz by default), so robot code only needs to call {@code setControl} when the request type or
 * its setpoint changes. A request is identified by its type plus a list of key values (the
 * setpoints that matter); it is transmitted when the type changes or a key value moves.
 */
public final class ControlSender {
  private static final double[] EXACT = {};

  private final TalonFX motor;
  private Class<?> lastType = null;
  private double[] lastKey = EXACT;
  private long sendCount = 0;

  public ControlSender(TalonFX motor) {
    this.motor = motor;
  }

  /**
   * Sends the request if its type changed or any key value changed at all.
   *
   * @param request request to send (a reused, mutated instance is fine)
   * @param key the setpoint values that identify this request
   * @return whether the request was transmitted
   */
  public boolean send(ControlRequest request, double... key) {
    return sendIfMoved(request, EXACT, key);
  }

  /**
   * Sends the request if its type changed or any key value moved by more than its deadband.
   *
   * @param request request to send (a reused, mutated instance is fine)
   * @param deadbands per-key deadband; keys without an entry use an exact comparison
   * @param key the setpoint values that identify this request
   * @return whether the request was transmitted
   */
  public boolean sendIfMoved(ControlRequest request, double[] deadbands, double... key) {
    if (request.getClass() == lastType && !changed(deadbands, key)) {
      return false;
    }
    motor.setControl(request);
    lastType = request.getClass();
    lastKey = key.clone();
    sendCount++;
    return true;
  }

  /** Forces the next send to transmit. */
  public void invalidate() {
    lastType = null;
  }

  /** Total number of requests transmitted since boot. */
  public long getSendCount() {
    return sendCount;
  }

  private boolean changed(double[] deadbands, double[] key) {
    if (key.length != lastKey.length) {
      return true;
    }
    for (int i = 0; i < key.length; i++) {
      double deadband = i < deadbands.length ? deadbands[i] : 0.0;
      if (Math.abs(key[i] - lastKey[i]) > deadband) {
        return true;
      }
    }
    return false;
  }
}
