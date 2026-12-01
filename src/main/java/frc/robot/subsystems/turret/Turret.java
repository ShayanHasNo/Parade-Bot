package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.TurretIO.TurretIOOutputMode;
import frc.robot.subsystems.turret.TurretIO.TurretIOOutputs;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * 360 degree turret.
 *
 * <p>Unlike the simple mechanisms, the request and the outputs differ: a request says "point at this
 * robot-relative angle" (any value, not wrapped), and Process turns that into a mechanism setpoint
 * inside the travel limits, picking whichever equivalent angle is closest to where the turret is now.
 * With exactly 360 degrees of travel, a target that crosses directly behind the robot makes the turret
 * swing the long way around; {@link #isAimed()} stays false until it gets there.
 */
public class Turret extends SubsystemBase {
    private record StateRequest(
            TurretIOOutputMode mode, double angleRad, double velocityRadPerSec, double volts) {}

    private static final StateRequest STOP = new StateRequest(TurretIOOutputMode.STOP, 0.0, 0.0, 0.0);

    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final TurretIOOutputs outputs = new TurretIOOutputs();
    private StateRequest requestedState = STOP;

    public Turret(TurretIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("Turret/Requested Mode", requestedState.mode());
        Logger.recordOutput("Turret/Requested Angle Rad", requestedState.angleRad());
        Logger.recordOutput("Turret/Requested Velocity", requestedState.velocityRadPerSec());
        outputs.mode = request.mode();
        switch (request.mode()) {
            case STOP -> {
                outputs.feedforwardVolts = 0.0;
                outputs.voltageOutput = 0.0;
            }
            case VOLTAGE -> {
                outputs.feedforwardVolts = 0.0;
                outputs.voltageOutput = request.volts();
            }
            case POSITION -> {
                outputs.positionRad =
                        wrapToTravel(request.angleRad(), inputs.positionRad, MIN_ANGLE_RAD, MAX_ANGLE_RAD);
                // Only feed forward once close; during a wrap the turret is far off anyway
                outputs.feedforwardVolts =
                        Math.abs(outputs.positionRad - inputs.positionRad) < Math.toRadians(20.0)
                                ? KV * request.velocityRadPerSec()
                                : 0.0;
                outputs.voltageOutput = 0.0;
            }
        }

        // Execute
        io.applyOutputs(outputs);
    }

    private void write(StateRequest request) {
        requestedState = request;
    }

    /**
     * Picks the mechanism angle that points the same way as {@code desiredRad} (mod 2 pi), lies inside
     * [minRad, maxRad], and is closest to {@code currentRad}. Falls back to clamping if no equivalent
     * angle is in range (only possible with less than 360 degrees of travel).
     */
    public static double wrapToTravel(double desiredRad, double currentRad, double minRad, double maxRad) {
        double base = MathUtil.angleModulus(desiredRad);
        double best = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int k = -2; k <= 2; k++) {
            double candidate = base + 2.0 * Math.PI * k;
            if (candidate < minRad - 1e-9 || candidate > maxRad + 1e-9) {
                continue;
            }
            double distance = Math.abs(candidate - currentRad);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = candidate;
            }
        }
        return Double.isNaN(best) ? MathUtil.clamp(base, minRad, maxRad) : best;
    }

    /** Current mechanism angle, 0 = robot-forward. */
    public double getAngleRad() {
        return inputs.positionRad;
    }

    @AutoLogOutput(key = "Turret/Aimed")
    public boolean isAimed() {
        return outputs.mode == TurretIOOutputMode.POSITION
                && Math.abs(outputs.positionRad - inputs.positionRad) < AIM_TOLERANCE_RAD;
    }

    // ---------------------------------------------------------------- actions

    /**
     * Points at a robot-relative angle.
     *
     * @param angleRad robot-relative angle (0 = forward, CCW positive), doesn't need wrapping
     * @param velocityRadPerSec how fast that angle is moving, for feedforward (e.g. -robot omega)
     */
    public void aimAt(double angleRad, double velocityRadPerSec) {
        write(new StateRequest(TurretIOOutputMode.POSITION, angleRad, velocityRadPerSec, 0.0));
    }

    /** Holds wherever the turret is right now. */
    public void hold() {
        aimAt(inputs.positionRad, 0.0);
    }

    public void stop() {
        write(STOP);
    }
}
