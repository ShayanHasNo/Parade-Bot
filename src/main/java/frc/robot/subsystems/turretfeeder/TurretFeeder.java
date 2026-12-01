package frc.robot.subsystems.turretfeeder;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turretfeeder.TurretFeederIO.TurretFeederIOOutputMode;
import frc.robot.subsystems.turretfeeder.TurretFeederIO.TurretFeederIOOutputs;
import org.littletonrobotics.junction.Logger;

/** Two-motor feeder that pushes balls from the conveyor into the turret's flywheel. */
public class TurretFeeder extends SubsystemBase {
    private final TurretFeederIO io;
    private final TurretFeederIOInputsAutoLogged inputs = new TurretFeederIOInputsAutoLogged();
    private final TurretFeederIOOutputs outputs = new TurretFeederIOOutputs();

    public TurretFeeder(TurretFeederIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("TurretFeeder", inputs);

        // Process
        if (DriverStation.isDisabled()) {
            stopOutputs();
        }

        // Write
        io.applyOutputs(outputs);
    }

    private void setVoltage(double topVolts, double bottomVolts) {
        outputs.mode = TurretFeederIOOutputMode.VOLTAGE;
        outputs.topVolts = topVolts;
        outputs.bottomVolts = bottomVolts;
    }

    private void stopOutputs() {
        outputs.mode = TurretFeederIOOutputMode.STOP;
        outputs.topVolts = 0.0;
        outputs.bottomVolts = 0.0;
    }

    public Command feed() {
        return startEnd(
                        () -> setVoltage(TurretFeederConstants.FEED_VOLTS, TurretFeederConstants.FEED_VOLTS),
                        this::stopOutputs)
                .withName("TurretFeeder Feed");
    }

    public Command reverse() {
        return startEnd(
                        () -> setVoltage(
                                TurretFeederConstants.REVERSE_VOLTS, TurretFeederConstants.REVERSE_VOLTS),
                        this::stopOutputs)
                .withName("TurretFeeder Reverse");
    }

    public Command stop() {
        return runOnce(this::stopOutputs).withName("TurretFeeder Stop");
    }
}
