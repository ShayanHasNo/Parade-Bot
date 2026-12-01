package frc.robot.subsystems.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.drive.DriveIO.DriveIOOutputMode;
import frc.robot.subsystems.drive.DriveIO.DriveIOOutputs;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
    private record StateRequest(DriveIOOutputMode mode, double leftVolts, double rightVolts) {}

    private static final StateRequest STOP = new StateRequest(DriveIOOutputMode.STOP, 0.0, 0.0);

    private final DifferentialDriveKinematics kinematics =
            new DifferentialDriveKinematics(DriveConstants.TRACK_WIDTH_METERS);
    private final DriveIO io;
    private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
    private final DriveIOOutputs outputs = new DriveIOOutputs();
    private StateRequest requestedState = STOP;

    public Drive(DriveIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Drive", inputs);

        // Process
        StateRequest request = DriverStation.isDisabled() ? STOP : requestedState;
        Logger.recordOutput("Drive/Requested Mode", requestedState.mode());
        Logger.recordOutput("Drive/Requested Left Volts", requestedState.leftVolts());
        Logger.recordOutput("Drive/Requested Right Volts", requestedState.rightVolts());
        outputs.mode = request.mode();
        outputs.leftVolts = request.leftVolts();
        outputs.rightVolts = request.rightVolts();

        // Execute
        io.applyOutputs(outputs);
    }

    private void write(StateRequest request) {
        requestedState = request;
    }

    /** Robot-relative velocity from the wheel encoders (vy is always 0 for a tank drive). */
    @AutoLogOutput(key = "Drive/Chassis Speeds")
    public ChassisSpeeds getChassisSpeeds() {
        return kinematics.toChassisSpeeds(new DifferentialDriveWheelSpeeds(
                inputs.leftVelocityRadPerSec * DriveConstants.WHEEL_RADIUS_METERS,
                inputs.rightVelocityRadPerSec * DriveConstants.WHEEL_RADIUS_METERS));
    }

    // ---------------------------------------------------------------- actions

    /** Arcade drive from joystick values in [-1, 1]. Inputs are squared for finer control. */
    public void arcadeDrive(double speed, double rotation) {
        var speeds = DifferentialDrive.arcadeDriveIK(speed, rotation, true);
        write(new StateRequest(
                DriveIOOutputMode.VOLTAGE,
                speeds.left * DriveConstants.MAX_DRIVE_VOLTS,
                speeds.right * DriveConstants.MAX_DRIVE_VOLTS));
    }

    public void stop() {
        write(STOP);
    }
}
