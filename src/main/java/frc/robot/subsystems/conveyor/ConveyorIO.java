package frc.robot.subsystems.conveyor;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface ConveyorIO {
    @AutoLog
    class ConveyorIOInputs {
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    enum ConveyorIOOutputMode {
        VOLTAGE,
        STOP
    }

    class ConveyorIOOutputs {
        @AutoLogOutput(key = "Conveyor/Output Mode")
        public ConveyorIOOutputMode mode = ConveyorIOOutputMode.STOP;

        @AutoLogOutput(key = "Conveyor/Applied Volts")
        public double voltageOutput = 0.0;
    }

    default void updateInputs(ConveyorIOInputs inputs) {}

    default void applyOutputs(ConveyorIOOutputs outputs) {}
}
