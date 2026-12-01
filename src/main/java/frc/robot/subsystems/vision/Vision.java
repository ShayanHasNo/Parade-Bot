package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {
    private final VisionIO io;
    private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

    public Vision(VisionIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Vision", inputs);
    }

    public double distanceFromTarget() {
        return inputs.distanceFromTarget;
    }

    public double getYaw() {
        return inputs.yaw;
    }

    public double getTagID() {
        return inputs.lastestTagID;
    }

    /** Where the tracked tag is relative to robot center (x forward, y left), if one is visible. */
    public Optional<Translation2d> getTargetRobotRelative() {
        if (!inputs.hasTarget) {
            return Optional.empty();
        }
        var cameraToTarget = new Transform3d(inputs.latestTargetObservation.translation3d(), new Rotation3d());
        var robotToTarget = new Pose3d().transformBy(VisionConstants.ROBOT_TO_CAMERA).transformBy(cameraToTarget);
        return Optional.of(robotToTarget.getTranslation().toTranslation2d());
    }
}
