package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Translation3d;
import org.photonvision.PhotonCamera;

public class VisionIOPhotonVision implements VisionIO {
    protected final PhotonCamera camera;

    public VisionIOPhotonVision(String name) {
        camera = new PhotonCamera(name);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        // getLatestResult() is deprecated; drain all unread results and keep the newest one.
        // If no new frame arrived this loop, keep the previous observation.
        for (var result : camera.getAllUnreadResults()) {
            inputs.hasTarget = result.hasTargets();
            if (result.hasTargets()) {
                var target = result.getBestTarget();
                inputs.latestTargetObservation =
                        new PoseObservation(
                                target.getFiducialId(),
                                target.getBestCameraToTarget().getTranslation(),
                                target.getYaw());
            } else {
                inputs.latestTargetObservation = new PoseObservation(0, new Translation3d(), 0);
            }
        }
        if (!inputs.connected) {
            inputs.hasTarget = false;
            inputs.latestTargetObservation = new PoseObservation(0, new Translation3d(), 0);
        }

        inputs.lastestTagID = inputs.latestTargetObservation.tagID();
        inputs.distanceFromTarget = inputs.latestTargetObservation.translation3d().getNorm();
        inputs.yaw = inputs.latestTargetObservation.yaw();
    }
}
