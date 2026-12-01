package frc.robot.subsystems.drive;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.util.Units;

public class DriveIOSparkMax implements DriveIO{
    private final SparkMax leftLeader;
    private final SparkMax leftFollower;
    private final SparkMax rightLeader;
    private final SparkMax rightFollower;

    private final RelativeEncoder leftLeaderEncoder;
    private final RelativeEncoder rightLeaderEncoder;


    public DriveIOSparkMax(){
        leftLeader = new SparkMax(3, SparkLowLevel.MotorType.kBrushless);
        leftFollower = new SparkMax(4, SparkLowLevel.MotorType.kBrushless);
        leftLeaderEncoder = leftLeader.getEncoder();
        rightLeader = new SparkMax(5, SparkLowLevel.MotorType.kBrushless);
        rightFollower = new SparkMax(6, SparkLowLevel.MotorType.kBrushless);
        rightLeaderEncoder  = rightLeader.getEncoder();

        var LeftLeaderConfig = new SparkMaxConfig();
        LeftLeaderConfig.inverted(false)
                .idleMode(SparkBaseConfig.IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(60);

        var RightLeaderConfig = new SparkMaxConfig();
        RightLeaderConfig.inverted(false)
                .idleMode(SparkBaseConfig.IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(60);

        var LeftFollowerConfig = new SparkMaxConfig();
        LeftFollowerConfig.inverted(false)
                .idleMode(SparkBaseConfig.IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(60)
                .follow(3, false);

        var RightFollowerConfig = new SparkMaxConfig();
        RightFollowerConfig.inverted(false)
                .idleMode(SparkBaseConfig.IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(60)
                .follow(5, false);
        leftLeader.configure(LeftLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        leftFollower.configure(LeftFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightLeader.configure(RightLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightFollower.configure(RightFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(DriveIOInputs inputs){
        inputs.leftAppliedVolts = leftLeader.getBusVoltage() * leftLeader.getAppliedOutput();
        inputs.leftCurrentAmps = leftLeader.getOutputCurrent();
        inputs.leftVelocityRadPerSec = wheelRadPerSec(leftLeaderEncoder.getVelocity());

        inputs.rightAppliedVolts = rightLeader.getBusVoltage() * rightLeader.getAppliedOutput();
        inputs.rightCurrentAmps = rightLeader.getOutputCurrent();
        inputs.rightVelocityRadPerSec =
                DriveConstants.RIGHT_VELOCITY_SIGN * wheelRadPerSec(rightLeaderEncoder.getVelocity());
    }

    /** Motor RPM -> wheel rad/s. */
    private static double wheelRadPerSec(double motorRpm) {
        return Units.rotationsPerMinuteToRadiansPerSecond(motorRpm) / DriveConstants.GEAR_RATIO;
    }

    @Override
    public void setVoltageLeft(double leftAppliedVolts){
        leftLeader.setVoltage(leftAppliedVolts);
    }

    @Override
    public void setVoltageRight(double rightAppliedVolts){
        rightLeader.setVoltage(rightAppliedVolts);
    }

    @Override
    public void setVelocityRadPerSecL(double leftVelocityRadPerSec){
        leftLeader.set(leftVelocityRadPerSec);
    }

    @Override
    public void setVelocityRadPerSecR(double rightVelocityRadPerSec){
        rightLeader.set(rightVelocityRadPerSec);
    }

}
