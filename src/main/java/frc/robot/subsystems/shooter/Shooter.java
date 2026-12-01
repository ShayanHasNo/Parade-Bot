package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputMode;
import frc.robot.subsystems.shooter.ShooterIO.ShooterIOOutputs;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Flywheel shooter mounted on the turret. */
public class Shooter extends SubsystemBase {
    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
    private final ShooterIOOutputs outputs = new ShooterIOOutputs();

    public Shooter(ShooterIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Shooter", inputs);

        // Process
        if (DriverStation.isDisabled()) {
            stopOutputs();
        }

        // Write
        io.applyOutputs(outputs);
    }

    private void setVelocity(double velocityRadPerSec) {
        outputs.mode = ShooterIOOutputMode.VELOCITY;
        outputs.velocityRadPerSec = velocityRadPerSec;
        outputs.feedforwardVolts = KS * Math.signum(velocityRadPerSec) + KV * velocityRadPerSec;
    }

    private void setVoltage(double volts) {
        outputs.mode = ShooterIOOutputMode.VOLTAGE;
        outputs.voltageOutput = volts;
    }

    private void stopOutputs() {
        outputs.mode = ShooterIOOutputMode.STOP;
        outputs.velocityRadPerSec = 0.0;
        outputs.feedforwardVolts = 0.0;
        outputs.voltageOutput = 0.0;
    }

    @AutoLogOutput(key = "Shooter/At Speed")
    public boolean atSpeed() {
        return outputs.mode == ShooterIOOutputMode.VELOCITY
                && outputs.velocityRadPerSec > 0.0
                && Math.abs(inputs.velocityRadPerSec - outputs.velocityRadPerSec)
                        < VELOCITY_TOLERANCE_RAD_PER_SEC;
    }

    /** Runs the flywheel at a (possibly changing) speed, stops when the command ends. */
    public Command runVelocity(DoubleSupplier velocityRadPerSec) {
        return runEnd(() -> setVelocity(velocityRadPerSec.getAsDouble()), this::stopOutputs)
                .withName("Shooter Run Velocity");
    }

    public Command reverse() {
        return startEnd(() -> setVoltage(REVERSE_VOLTS), this::stopOutputs).withName("Shooter Reverse");
    }

    public Command stop() {
        return runOnce(this::stopOutputs).withName("Shooter Stop");
    }
}
