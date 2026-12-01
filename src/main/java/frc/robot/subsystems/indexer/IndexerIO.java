package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface IndexerIO {
    @AutoLog
    class IndexerIOInputs {
        public double percentOutput = 0.0;
        public double volts = 0.0;
        public double amps = 0.0;
    }

    enum IndexerIOOutputMode {
        VOLTAGE,
        STOP
    }

    class IndexerIOOutputs {
        @AutoLogOutput(key = "Indexer/Output Mode")
        public IndexerIOOutputMode mode = IndexerIOOutputMode.STOP;

        @AutoLogOutput(key = "Indexer/Applied Volts")
        public double voltageOutput = 0.0;
    }

    default void updateInputs(IndexerIOInputs inputs) {}

    default void applyOutputs(IndexerIOOutputs outputs) {}
}
