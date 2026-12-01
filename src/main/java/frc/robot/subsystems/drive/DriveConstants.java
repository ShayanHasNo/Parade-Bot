package frc.robot.subsystems.drive;

import edu.wpi.first.math.util.Units;

public class DriveConstants {
    // TODO: measure on the robot. Used to turn wheel speeds into robot velocity for shoot-on-the-move.
    public static final double WHEEL_RADIUS_METERS = Units.inchesToMeters(3.0);
    public static final double GEAR_RATIO = 8.45; // motor rotations per wheel rotation
    public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(22.0);

    /** Flip if forward driving shows a negative right-side velocity in the logs. */
    public static final double RIGHT_VELOCITY_SIGN = 1.0;

    /** Volts at full stick, as before. */
    public static final double MAX_DRIVE_VOLTS = 7.0;
}
