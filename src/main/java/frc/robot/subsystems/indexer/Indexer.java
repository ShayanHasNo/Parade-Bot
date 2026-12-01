package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputMode;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputs;
import org.littletonrobotics.junction.Logger;

/**
 * Read -> Process -> Execute. Actions only {@link #write} a {@link StateRequest}; {@link #periodic()}
 * turns the latest request into outputs and sends them. Commands live in the Orchestrator.
 */
public class Indexer extends SubsystemBase {
    private record StateRequest(IndexerIOOutputMode mode, double volts) {}

    private static final StateRequest STOP = new StateRequest(IndexerIOOutputMode.STOP, 0.0);

    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
    private final IndexerIOOutputs outputs = new IndexerIOOutputs();
    private StateRequest requestedState = STOP;

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("Indexer/Requested Mode", requestedState.mode());
        Logger.recordOutput("Indexer/Requested Volts", requestedState.volts());
        outputs.mode = request.mode();
        outputs.voltageOutput = request.volts();

        // Execute
        io.applyOutputs(outputs);
    }

    private void write(StateRequest request) {
        requestedState = request;
    }

    // ---------------------------------------------------------------- actions

    public void feed() {
        write(new StateRequest(IndexerIOOutputMode.VOLTAGE, IndexerConstants.FEED_VOLTS));
    }

    public void reverse() {
        write(new StateRequest(IndexerIOOutputMode.VOLTAGE, IndexerConstants.REVERSE_VOLTS));
    }

    public void stop() {
        write(STOP);
    }
}
