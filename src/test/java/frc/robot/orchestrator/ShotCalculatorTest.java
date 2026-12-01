package frc.robot.orchestrator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class ShotCalculatorTest {
    private static final Translation2d CENTER = new Translation2d();

    @Test
    void stationaryShotAimsStraightAtTarget() {
        var shot = ShotCalculator.calculate(new Translation2d(3.0, 0.0), new ChassisSpeeds(), CENTER, 0.0);
        assertTrue(shot.valid());
        assertEquals(0.0, shot.turretAngleRad(), 1e-9);
        assertEquals(3.0, shot.distanceMeters(), 1e-9);
        assertEquals(0.0, shot.turretVelocityRadPerSec(), 1e-9);
    }

    @Test
    void drivingForwardPastTargetLeadsBackward() {
        // Target 3 m to the left, robot driving forward: the ball carries forward, so aim behind it
        var shot = ShotCalculator.calculate(
                new Translation2d(0.0, 3.0), new ChassisSpeeds(2.0, 0.0, 0.0), CENTER, 0.0);
        assertTrue(shot.valid());
        assertTrue(shot.turretAngleRad() > Math.PI / 2.0, "should aim behind the target");
    }

    @Test
    void drivingTowardTargetShortensShot() {
        var still = ShotCalculator.calculate(new Translation2d(4.0, 0.0), new ChassisSpeeds(), CENTER, 0.0);
        var moving = ShotCalculator.calculate(
                new Translation2d(4.0, 0.0), new ChassisSpeeds(1.5, 0.0, 0.0), CENTER, 0.0);
        assertTrue(moving.distanceMeters() < still.distanceMeters());
        assertTrue(moving.flywheelRadPerSec() < still.flywheelRadPerSec());
        assertEquals(0.0, moving.turretAngleRad(), 1e-9);
    }

    @Test
    void spinningRobotFeedsTurretOpposite() {
        var shot = ShotCalculator.calculate(
                new Translation2d(3.0, 0.0), new ChassisSpeeds(0.0, 0.0, 2.0), CENTER, 0.0);
        assertEquals(-2.0, shot.turretVelocityRadPerSec(), 1e-9);
    }

    @Test
    void outOfRangeIsInvalidAndHoldsAngle() {
        var shot = ShotCalculator.calculate(new Translation2d(20.0, 0.0), new ChassisSpeeds(), CENTER, 1.23);
        assertFalse(shot.valid());
        assertEquals(1.23, shot.turretAngleRad(), 1e-9);
    }
}
