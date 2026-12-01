package frc.robot.orchestrator;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Shoot-on-the-move math, done entirely in the robot's frame so it only needs the target position
 * from vision and the robot's velocity from the drive encoders (no field odometry needed).
 *
 * <p>The ball keeps whatever velocity the turret had when it left, so while moving we aim at a
 * <b>virtual target</b>: the real target shifted backwards by (turret velocity x time of flight).
 * Time of flight depends on distance, which depends on the virtual target, so we iterate a few times
 * until it settles.
 */
public final class ShotCalculator {
    /** Distance (m) -> flywheel speed (rad/s). TUNE these with real shots. */
    private static final InterpolatingDoubleTreeMap FLYWHEEL_MAP = new InterpolatingDoubleTreeMap();

    /** Distance (m) -> ball time of flight (s). TUNE: film shots or time them. */
    private static final InterpolatingDoubleTreeMap TIME_OF_FLIGHT_MAP = new InterpolatingDoubleTreeMap();

    public static final double MIN_DISTANCE_METERS = 1.0;
    public static final double MAX_DISTANCE_METERS = 6.0;
    private static final int ITERATIONS = 5;

    static {
        FLYWHEEL_MAP.put(1.0, 300.0);
        FLYWHEEL_MAP.put(2.0, 340.0);
        FLYWHEEL_MAP.put(3.0, 380.0);
        FLYWHEEL_MAP.put(4.0, 420.0);
        FLYWHEEL_MAP.put(5.0, 460.0);
        FLYWHEEL_MAP.put(6.0, 500.0);

        TIME_OF_FLIGHT_MAP.put(1.0, 0.45);
        TIME_OF_FLIGHT_MAP.put(2.0, 0.60);
        TIME_OF_FLIGHT_MAP.put(3.0, 0.75);
        TIME_OF_FLIGHT_MAP.put(4.0, 0.90);
        TIME_OF_FLIGHT_MAP.put(5.0, 1.05);
        TIME_OF_FLIGHT_MAP.put(6.0, 1.20);
    }

    private ShotCalculator() {}

    /**
     * @param targetRobotRelative target position relative to robot center (x forward, y left), meters
     * @param robotVelocity robot-relative velocity from the drivetrain
     * @param robotToTurret turret pivot position relative to robot center, meters
     * @param holdTurretAngleRad turret angle to report if the shot is invalid
     */
    public static ShotSolution calculate(
            Translation2d targetRobotRelative,
            ChassisSpeeds robotVelocity,
            Translation2d robotToTurret,
            double holdTurretAngleRad) {
        Translation2d turretToTarget = targetRobotRelative.minus(robotToTurret);

        // Velocity of the turret (and so the ball at launch): robot translation + rotation about center
        double omega = robotVelocity.omegaRadiansPerSecond;
        Translation2d turretVelocity = new Translation2d(
                robotVelocity.vxMetersPerSecond - omega * robotToTurret.getY(),
                robotVelocity.vyMetersPerSecond + omega * robotToTurret.getX());

        Translation2d virtualTarget = turretToTarget;
        for (int i = 0; i < ITERATIONS; i++) {
            double timeOfFlight = TIME_OF_FLIGHT_MAP.get(virtualTarget.getNorm());
            virtualTarget = turretToTarget.minus(turretVelocity.times(timeOfFlight));
        }

        double distance = virtualTarget.getNorm();
        if (distance < MIN_DISTANCE_METERS || distance > MAX_DISTANCE_METERS) {
            return ShotSolution.invalid(holdTurretAngleRad);
        }

        // How fast the aim angle sweeps as the robot drives/turns: d(atan2(y, x))/dt where the target
        // moves at -(robot velocity) - omega x position in the robot frame.
        double px = virtualTarget.getX();
        double py = virtualTarget.getY();
        double turretVelocityRadPerSec =
                (py * robotVelocity.vxMetersPerSecond - px * robotVelocity.vyMetersPerSecond)
                                / (distance * distance)
                        - omega;

        return new ShotSolution(
                true,
                virtualTarget.getAngle().getRadians(),
                turretVelocityRadPerSec,
                FLYWHEEL_MAP.get(distance),
                distance);
    }
}
