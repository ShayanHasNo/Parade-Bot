package frc.robot.orchestrator;

/**
 * Everything needed to take one shot, all robot-relative.
 *
 * @param valid false when there's no target (or it's out of range); don't feed on an invalid shot
 * @param turretAngleRad where to point the turret, 0 = robot-forward, CCW positive (not wrapped)
 * @param turretVelocityRadPerSec how fast that angle is changing, used as turret feedforward
 * @param flywheelRadPerSec flywheel speed for this shot
 * @param distanceMeters distance from the turret to the virtual (motion-compensated) target
 */
public record ShotSolution(
        boolean valid,
        double turretAngleRad,
        double turretVelocityRadPerSec,
        double flywheelRadPerSec,
        double distanceMeters) {

    public static ShotSolution invalid(double holdTurretAngleRad) {
        return new ShotSolution(false, holdTurretAngleRad, 0.0, 0.0, 0.0);
    }
}
