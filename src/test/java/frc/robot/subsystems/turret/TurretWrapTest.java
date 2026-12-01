package frc.robot.subsystems.turret;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class TurretWrapTest {
    private static final double MIN = -Math.PI;
    private static final double MAX = Math.PI;
    private static final double EPS = 1e-9;

    private static double wrap(double desiredDeg, double currentDeg) {
        return Math.toDegrees(
                Turret.wrapToTravel(Math.toRadians(desiredDeg), Math.toRadians(currentDeg), MIN, MAX));
    }

    @Test
    void reachableAngleIsUsedDirectly() {
        assertEquals(90.0, wrap(90.0, 0.0), EPS);
        assertEquals(-45.0, wrap(-45.0, 30.0), EPS);
    }

    @Test
    void unwrappedGoalIsNormalized() {
        // 450 deg points the same way as 90 deg
        assertEquals(90.0, wrap(450.0, 0.0), EPS);
        assertEquals(-90.0, wrap(270.0, 0.0), EPS);
    }

    @Test
    void crossingTheBackForcesTheLongWayAround() {
        // At +179, a target at -179 (2 deg away through the back) can't be reached through the back
        assertEquals(-179.0, wrap(-179.0, 179.0), 1e-6);
        assertEquals(179.0, wrap(179.0, -179.0), 1e-6);
    }

    @Test
    void exactlyBehindPicksTheNearerEnd() {
        assertEquals(180.0, wrap(180.0, 170.0), 1e-6);
        assertEquals(-180.0, wrap(180.0, -170.0), 1e-6);
    }

    @Test
    void neverLeavesTravelLimits() {
        for (int desired = -720; desired <= 720; desired += 7) {
            for (int current = -180; current <= 180; current += 13) {
                double result = wrap(desired, current);
                assert result >= -180.0 - 1e-6 && result <= 180.0 + 1e-6 : result;
            }
        }
    }

    @Test
    void largerTravelPrefersTheShortWay() {
        // With 540 deg of travel there are two choices; take the closer one
        double result = Turret.wrapToTravel(
                Math.toRadians(-170.0), Math.toRadians(170.0), Math.toRadians(-270.0), Math.toRadians(270.0));
        assertEquals(190.0, Math.toDegrees(result), 1e-6);
    }
}
