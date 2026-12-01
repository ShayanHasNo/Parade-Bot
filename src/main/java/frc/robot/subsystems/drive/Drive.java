package frc.robot.subsystems.drive;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
    private final DifferentialDriveKinematics kinematics =
            new DifferentialDriveKinematics(DriveConstants.TRACK_WIDTH_METERS);
    private final DriveIO io;
    private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
    public Drive(DriveIO io){
        this.io = io;
    }
    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Drive", inputs);
    }
    /** Robot-relative velocity from the wheel encoders (vy is always 0 for a tank drive). */
    @AutoLogOutput(key = "Drive/Chassis Speeds")
    public ChassisSpeeds getChassisSpeeds() {
        return kinematics.toChassisSpeeds(new DifferentialDriveWheelSpeeds(
                inputs.leftVelocityRadPerSec * DriveConstants.WHEEL_RADIUS_METERS,
                inputs.rightVelocityRadPerSec * DriveConstants.WHEEL_RADIUS_METERS));
    }

    public Command arcadeDrive(DoubleSupplier speedX, DoubleSupplier rotation) {
        return Commands.run(
            () -> {
                var speeds = DifferentialDrive.arcadeDriveIK(speedX.getAsDouble(), rotation.getAsDouble(), true);
                Logger.recordOutput("Drive/LeftSpeeds", speeds.left);
                Logger.recordOutput("Drive/RightSpeeds", speeds.right);
                io.setVoltageLeft(speeds.left * 7);
                io.setVoltageRight(speeds.right * 7);
            }, this);
    }
}
