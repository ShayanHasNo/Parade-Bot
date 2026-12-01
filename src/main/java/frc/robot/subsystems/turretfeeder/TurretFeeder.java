package frc.robot.subsystems.turretfeeder;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turretfeeder.TurretFeederIO.TurretFeederIOOutputMode;
import frc.robot.subsystems.turretfeeder.TurretFeederIO.TurretFeederIOOutputs;
import org.littletonrobotics.junction.Logger;

/** Two-motor feeder that pushes balls from the conveyor into the turret's flywheel. */
public class TurretFeeder extends SubsystemBase {
    private record StateRequest(TurretFeederIOOutputMode mode, double topVolts, double bottomVolts) {}

    private static final StateRequest STOP = new StateRequest(TurretFeederIOOutputMode.STOP, 0.0, 0.0);

    private final TurretFeederIO io;
    private final TurretFeederIOInputsAutoLogged inputs = new TurretFeederIOInputsAutoLogged();
    private final TurretFeederIOOutputs outputs = new TurretFeederIOOutputs();
    private StateRequest requestedState = STOP;

    public TurretFeeder(TurretFeederIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("TurretFeeder", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("TurretFeeder/Requested Mode", requestedState.mode());
        Logger.recordOutput("TurretFeeder/Requested Top Volts", requestedState.topVolts());
        Logger.recordOutput("TurretFeeder/Requested Bottom Volts", requestedState.bottomVolts());
        outputs.mode = request.mode();
        outputs.topVolts = request.topVolts();
        outputs.bottomVolts = request.bottomVolts();

        // Execute
        io.applyOutputs(outputs);
    }

    private void write(StateRequest request) {
        requestedState = request;
    }

    // ---------------------------------------------------------------- actions

    public void feed() {
        write(new StateRequest(
                TurretFeederIOOutputMode.VOLTAGE,
                TurretFeederConstants.FEED_VOLTS,
                TurretFeederConstants.FEED_VOLTS));
    }

    public void reverse() {
        write(new StateRequest(
                TurretFeederIOOutputMode.VOLTAGE,
                TurretFeederConstants.REVERSE_VOLTS,
                TurretFeederConstants.REVERSE_VOLTS));
    }

    public void stop() {
        write(STOP);
    }
}
