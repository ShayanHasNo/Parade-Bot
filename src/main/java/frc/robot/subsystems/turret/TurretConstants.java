package frc.robot.subsystems.turret;

import edu.wpi.first.math.geometry.Translation2d;

public class TurretConstants {
    // TODO: confirm CAN ID, direction and gearing on the robot
    public static final int TURRET_MOTOR_ID = 12;
    public static final boolean INVERTED = false;
    public static final int CURRENT_LIMIT_AMPS = 30;

    /** Motor rotations per turret rotation. */
    public static final double GEAR_RATIO = 50.0;

    /**
     * Mechanism travel limits (radians, 0 = turret facing robot-forward, CCW positive). The turret has
     * 360 degrees of travel total, so it can't spin through the back: crossing it means wrapping the
     * long way around.
     */
    public static final double MIN_ANGLE_RAD = -Math.PI;
    public static final double MAX_ANGLE_RAD = Math.PI;

    /** Extra margin past the travel limits where the Spark's soft limits kick in. */
    public static final double SOFT_LIMIT_MARGIN_RAD = Math.toRadians(3.0);

    /** Turret must be within this of its setpoint to count as aimed. */
    public static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);

    /** Turret pivot location relative to robot center (x forward, y left), meters. */
    public static final Translation2d ROBOT_TO_TURRET = new Translation2d(0.0, 0.0);

    // Closed loop (runs on the Spark, units are duty cycle per radian). TUNE.
    public static final double KP = 0.8;
    public static final double KD = 0.0;
    /** Velocity feedforward, volts per (rad/s) of turret motion. Used to cancel robot rotation. TUNE. */
    public static final double KV = 0.0;
}
