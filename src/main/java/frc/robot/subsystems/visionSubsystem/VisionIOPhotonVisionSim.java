package frc.robot.subsystems.visionSubsystem;

import static org.wpilib.units.Units.*;

import frc.robot.Constants;
import frc.robot.subsystems.visionSubsystem.VisionConstants.CameraConfig;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;

/**
 * Simulated camera IO backed by PhotonVision's {@link VisionSystemSim}. We use this for every
 * camera in sim (both Lumas and Limelights) so mounts, FOVs, latency, and rejection filters all get
 * tested the same way on a laptop.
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

        var sim = config.sim();
        var c = new SimCameraProperties();
        c.setCalibration(sim.widthPx(), sim.heightPx(), sim.diagonalFov());
        c.setCalibError(sim.calibAvgErrorPx(), sim.calibStdDevPx());
        c.setFPS(sim.fps());
        c.setAvgLatencyMs(sim.avgLatency().in(Milliseconds));
        c.setLatencyStdDevMs(sim.latencyStdDev().in(Milliseconds));

        cameraSim = new PhotonCameraSim(camera, c);
        // Disable MJPEG rendering so desktop sim stays fast unless we're debugging streams.
        cameraSim.enableRawStream(false);
        cameraSim.enableProcessedStream(false);
        cameraSim.enableDrawWireframe(false);

        visionSim.addCamera(cameraSim, config.robotToCamera());
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // Step the shared VisionSystemSim once per AdvantageKit loop even with multiple cameras.
        var now = Logger.getTimestamp();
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
