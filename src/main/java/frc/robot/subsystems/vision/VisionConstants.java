package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public class VisionConstants {
    public static final String CAMERA_NAME = "VGA_USB_Camera";

    /**
     * Camera position on the chassis (x forward, y left, z up, meters) and its rotation. Assumes the
     * camera is fixed to the robot, NOT riding on the turret. TODO: measure.
     */
    public static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, 0.0));
}
