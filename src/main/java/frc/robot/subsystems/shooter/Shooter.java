package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputMode;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputs;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Flywheel shooter mounted on the turret. */
public class Shooter extends SubsystemBase {
    private record StateRequest(ShooterIOOutputMode mode, double velocityRadPerSec, double volts) {}

    private static final StateRequest STOP = new StateRequest(ShooterIOOutputMode.STOP, 0.0, 0.0);

    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
    private final ShooterIOOutputs outputs = new ShooterIOOutputs();
    private StateRequest requestedState = STOP;

    public Shooter(ShooterIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Shooter", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("Shooter/Requested Mode", requestedState.mode());
        Logger.recordOutput("Shooter/Requested Velocity", requestedState.velocityRadPerSec());
        Logger.recordOutput("Shooter/Requested Volts", requestedState.volts());
        outputs.mode = request.mode();
        outputs.velocityRadPerSec = request.velocityRadPerSec();
        outputs.voltageOutput = request.volts();
        outputs.feedforwardVolts = request.mode() == ShooterIOOutputMode.VELOCITY
                ? KS * Math.signum(request.velocityRadPerSec()) + KV * request.velocityRadPerSec()
                : 0.0;

        // Execute
        io.applyOutputs(outputs);
    }

    private void write(StateRequest request) {
        requestedState = request;
    }

    @AutoLogOutput(key = "Shooter/At Speed")
    public boolean atSpeed() {
        return outputs.mode == ShooterIOOutputMode.VELOCITY
                && outputs.velocityRadPerSec > 0.0
                && Math.abs(inputs.velocityRadPerSec - outputs.velocityRadPerSec)
                        < VELOCITY_TOLERANCE_RAD_PER_SEC;
    }

    // ---------------------------------------------------------------- actions

    public void runVelocity(double velocityRadPerSec) {
        write(new StateRequest(ShooterIOOutputMode.VELOCITY, velocityRadPerSec, 0.0));
    }

    public void reverse() {
        write(new StateRequest(ShooterIOOutputMode.VOLTAGE, 0.0, REVERSE_VOLTS));
    }

    public void stop() {
        write(STOP);
    }
}
