package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.TurretIO.TurretIOOutputMode;
import frc.robot.subsystems.turret.TurretIO.TurretIOOutputs;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * 360 degree turret.
 *
 * <p>Commands set a <b>goal</b> as a robot-relative angle (any value, it doesn't need to be wrapped).
 * The process step in {@link #periodic()} turns that goal into a mechanism setpoint that stays inside
 * the travel limits, picking whichever equivalent angle is closest to where the turret is now. With
 * exactly 360 degrees of travel, a target that crosses directly behind the robot makes the turret
 * swing the long way around; {@link #isAimed()} stays false until it gets there.
 */
public class Turret extends SubsystemBase {
    private enum GoalType {
        STOP,
        ANGLE
    }

    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final TurretIOOutputs outputs = new TurretIOOutputs();

    private GoalType goalType = GoalType.STOP;
    private double goalAngleRad = 0.0;
    private double goalVelocityRadPerSec = 0.0;

    public Turret(TurretIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);

        // Process
        if (DriverStation.isDisabled()) {
            goalType = GoalType.STOP;
        }
        switch (goalType) {
            case STOP -> {
                outputs.mode = TurretIOOutputMode.STOP;
                outputs.feedforwardVolts = 0.0;
                outputs.voltageOutput = 0.0;
            }
            case ANGLE -> {
                outputs.mode = TurretIOOutputMode.POSITION;
                outputs.positionRad =
                        wrapToTravel(goalAngleRad, inputs.positionRad, MIN_ANGLE_RAD, MAX_ANGLE_RAD);
                // Only feed forward once we're close; during a wrap the turret is far off anyway
                outputs.feedforwardVolts =
                        Math.abs(outputs.positionRad - inputs.positionRad) < Math.toRadians(20.0)
                                ? KV * goalVelocityRadPerSec
                                : 0.0;
            }
        }
        Logger.recordOutput("Turret/Goal Rad", goalAngleRad);

        // Write
        io.applyOutputs(outputs);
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

    private void setGoal(double robotRelativeAngleRad, double velocityRadPerSec) {
        goalType = GoalType.ANGLE;
        goalAngleRad = robotRelativeAngleRad;
        goalVelocityRadPerSec = velocityRadPerSec;
    }

    private void holdCurrentAngle() {
        setGoal(inputs.positionRad, 0.0);
    }

    /**
     * Continuously aims at a robot-relative angle.
     *
     * @param angleRad robot-relative angle to point at (0 = forward, CCW positive)
     * @param velocityRadPerSec how fast that angle is moving, for feedforward (e.g. -robot omega)
     */
    public Command track(DoubleSupplier angleRad, DoubleSupplier velocityRadPerSec) {
        return run(() -> setGoal(angleRad.getAsDouble(), velocityRadPerSec.getAsDouble()))
                .finallyDo(this::holdCurrentAngle)
                .withName("Turret Track");
    }

    /** Goes to a fixed robot-relative angle and holds it. */
    public Command goToAngle(double angleRad) {
        return run(() -> setGoal(angleRad, 0.0)).withName("Turret Go To Angle");
    }

    public Command stop() {
        return runOnce(() -> goalType = GoalType.STOP).withName("Turret Stop");
    }
}
