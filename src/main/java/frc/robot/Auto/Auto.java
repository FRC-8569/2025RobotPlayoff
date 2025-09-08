package frc.robot.Auto;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Drivetrain.CommandSwerveDrivetrain;

public class Auto{
    public CommandSwerveDrivetrain drivetrain;
    public SwerveRequest.ApplyRobotSpeeds autoDrive;

    public Auto(CommandSwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        autoDrive = new ApplyRobotSpeeds()
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                .withSteerRequestType(SteerRequestType.Position);
    }

    public void calcPath(Pose2d pose){
    }

}
