package frc.robot.subsystems.vision;

import static org.wpilib.units.Units.Milliseconds;

import frc.robot.Constants;
import frc.robot.subsystems.vision.VisionConstants.CameraConfig;
import frc.robot.subsystems.vision.VisionConstants.SimConfig;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;

/**
 * Physics-simulated {@link VisionIO} backed by PhotonVision's {@link VisionSystemSim}.
 *
 * <p>Used for every camera in {@link Constants.Mode#SIM} — both Luma cameras and simulated
 * Limelights — so every mount, FOV, latency profile, and rejection filter is exercised identically
 * in simulation with zero hardware-specific branching in {@link Vision}.
 */
public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
  private static VisionSystemSim visionSim;
  private static long lastSimUpdateTimestamp = Long.MIN_VALUE;

  private final Supplier<Pose2d> poseSupplier;
  private final PhotonCameraSim cameraSim;

  public VisionIOPhotonVisionSim(CameraConfig config, Supplier<Pose2d> poseSupplier) {
    super(config);
    this.poseSupplier = poseSupplier;

    if (visionSim == null) {
      visionSim = new VisionSystemSim("VisionSim");
      visionSim.addAprilTags(Constants.FIELD);
    }

    SimConfig sim = config.sim();
    SimCameraProperties props = new SimCameraProperties();
    props.setCalibration(sim.widthPx(), sim.heightPx(), sim.diagonalFov());
    props.setCalibError(sim.calibAvgErrorPx(), sim.calibStdDevPx());
    props.setFPS(sim.fps());
    props.setAvgLatencyMs(sim.avgLatency().in(Milliseconds));
    props.setLatencyStdDevMs(sim.latencyStdDev().in(Milliseconds));

    this.cameraSim = new PhotonCameraSim(camera, props);
    // Keep desktop sim fast and clean: disable MJPEG video rendering unless debugging streams.
    this.cameraSim.enableRawStream(false);
    this.cameraSim.enableProcessedStream(false);
    this.cameraSim.enableDrawWireframe(false);

    visionSim.addCamera(cameraSim, config.robotToCamera());
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // Update the shared VisionSystemSim at most once per AdvantageKit loop tick.
    long now = Logger.getTimestamp();
    if (now != lastSimUpdateTimestamp) {
      lastSimUpdateTimestamp = now;
      visionSim.update(poseSupplier.get());
    }
    super.updateInputs(inputs);
  }

  @Override
  public void close() {
    if (visionSim != null) {
      visionSim.removeCamera(cameraSim);
    }
    cameraSim.close();
    super.close();
  }
}
