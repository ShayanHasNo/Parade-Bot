package frc.robot.subsystems.conveyor;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.conveyor.ConveyorIO.ConveyorIOOutputMode;
import frc.robot.subsystems.conveyor.ConveyorIO.ConveyorIOOutputs;
import org.littletonrobotics.junction.Logger;

/** Single-motor conveyor belt that carries balls up to the turret feeder. */
public class Conveyor extends SubsystemBase {
    private record StateRequest(ConveyorIOOutputMode mode, double volts) {}

    private static final StateRequest STOP = new StateRequest(ConveyorIOOutputMode.STOP, 0.0);

    private final ConveyorIO io;
    private final ConveyorIOInputsAutoLogged inputs = new ConveyorIOInputsAutoLogged();
    private final ConveyorIOOutputs outputs = new ConveyorIOOutputs();
    private StateRequest requestedState = STOP;

    public Conveyor(ConveyorIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Conveyor", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("Conveyor/Requested Mode", requestedState.mode());
        Logger.recordOutput("Conveyor/Requested Volts", requestedState.volts());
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
        write(new StateRequest(ConveyorIOOutputMode.VOLTAGE, ConveyorConstants.FEED_VOLTS));
    }

    public void reverse() {
        write(new StateRequest(ConveyorIOOutputMode.VOLTAGE, ConveyorConstants.REVERSE_VOLTS));
    }

    public void stop() {
        write(STOP);
    }
}
