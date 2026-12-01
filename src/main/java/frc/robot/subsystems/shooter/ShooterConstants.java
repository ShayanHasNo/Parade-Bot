package frc.robot.subsystems.shooter;

public class ShooterConstants {
    public static final int SHOOTER_MOTOR_ID = 8;
    public static final boolean INVERTED = false;
    public static final int CURRENT_LIMIT_AMPS = 40;

    /** Motor rotations per flywheel rotation. */
    public static final double GEAR_RATIO = 1.0;

    /** Flywheel counts as "at speed" within this many rad/s of the setpoint. */
    public static final double VELOCITY_TOLERANCE_RAD_PER_SEC = 15.0;

    /** Flywheel speed for the fixed fallback shot (no vision). TUNE. */
    public static final double FALLBACK_SHOT_RAD_PER_SEC = 400.0;

    public static final double REVERSE_VOLTS = -6.0;

    // Velocity closed loop. KP runs on the Spark (duty cycle per rad/s); KS/KV are volts. TUNE.
    public static final double KP = 0.0002;
    public static final double KD = 0.0;
    public static final double KS = 0.1;
    public static final double KV = 0.019; // ~12V / NEO free speed (~594 rad/s)
}
