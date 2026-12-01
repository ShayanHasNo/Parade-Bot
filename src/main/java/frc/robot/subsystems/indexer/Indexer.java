package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputMode;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputs;
import org.littletonrobotics.junction.Logger;

/**
 * Read -> process -> write subsystem.
 *
 * <ul>
 *   <li><b>Read:</b> {@code io.updateInputs()} fills the logged inputs.
 *   <li><b>Process:</b> commands only change {@link #outputs}; nothing touches hardware directly.
 *   <li><b>Write:</b> {@code io.applyOutputs()} sends the outputs to the motor once per loop.
 * </ul>
 */
public class Indexer extends SubsystemBase {
    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
    private final IndexerIOOutputs outputs = new IndexerIOOutputs();

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);

        // Process
        if (DriverStation.isDisabled()) {
            stopOutputs();
        }

        // Write
        io.applyOutputs(outputs);
    }

    private void setVoltage(double volts) {
        outputs.mode = IndexerIOOutputMode.VOLTAGE;
        outputs.voltageOutput = volts;
    }

    private void stopOutputs() {
        outputs.mode = IndexerIOOutputMode.STOP;
        outputs.voltageOutput = 0.0;
    }

    /** Runs the indexer forward while scheduled, stops when it ends. */
    public Command feed() {
        return startEnd(() -> setVoltage(IndexerConstants.FEED_VOLTS), this::stopOutputs)
                .withName("Indexer Feed");
    }

    /** Runs the indexer backward while scheduled, stops when it ends. */
    public Command reverse() {
        return startEnd(() -> setVoltage(IndexerConstants.REVERSE_VOLTS), this::stopOutputs)
                .withName("Indexer Reverse");
    }

    public Command stop() {
        return runOnce(this::stopOutputs).withName("Indexer Stop");
    }
}
