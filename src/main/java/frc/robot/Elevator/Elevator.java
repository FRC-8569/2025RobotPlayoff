package frc.robot.Elevator;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Elevator.Constants.ReefHeight;

public class Elevator extends SubsystemBase {
    public SparkMax LeftMotor, RightMotor, ShooterMotor;
    public RelativeEncoder MotionEncoder;
    public SparkClosedLoopController MotionPID;
    private SparkMaxConfig LeftConfig, RightConfig, ShooterConfig;
    public DoublePublisher ElevatorPosition;
    public StringPublisher ReefHeightPosition;

    public Elevator() {
        LeftMotor = new SparkMax(Constants.LeftID, MotorType.kBrushless);
        RightMotor = new SparkMax(Constants.RightID, MotorType.kBrushless);
        ShooterMotor = new SparkMax(Constants.ShooterID, MotorType.kBrushless);
        MotionEncoder = LeftMotor.getAlternateEncoder();
        MotionPID = LeftMotor.getClosedLoopController();

        LeftConfig = new SparkMaxConfig();
        RightConfig = new SparkMaxConfig();
        ShooterConfig = new SparkMaxConfig();

        LeftConfig
                .idleMode(IdleMode.kBrake)
                .inverted(true)
                .smartCurrentLimit(20)
                .voltageCompensation(12);

        LeftConfig.alternateEncoder
                .inverted(false)
                .positionConversionFactor(Constants.PositionConvertionFactor)
                .velocityConversionFactor(Constants.VelocityConvertionFactor);

        LeftConfig.closedLoop
                .pidf(Constants.PID[0], Constants.PID[1], Constants.PID[2], Constants.PID[3])
                .feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder);

        // * item break

        RightConfig
                .idleMode(IdleMode.kBrake)
                .follow(LeftMotor, true);

        // * item break

        ShooterConfig
                .idleMode(IdleMode.kBrake)
                .inverted(true)
                .smartCurrentLimit(40)
                .voltageCompensation(12)
                .disableFollowerMode();

        LeftMotor.configure(LeftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        RightMotor.configure(RightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        ShooterMotor.configure(ShooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        ElevatorPosition = NetworkTableInstance.getDefault().getDoubleTopic("Elevator/Position").publish();
        ReefHeightPosition = NetworkTableInstance.getDefault().getStringTopic("Elevator/ReefHeight").publish();
    }

    public Command elevate(double height) {
        return run(() -> {
            MotionPID.setReference(height, ControlType.kPosition);
        });
    }

    public Command elevate(ReefHeight height) {
        return elevate(height.getHeight()).until(() -> getHeight() == height);
    }

    public double getHeightPrecise() {
        return MotionEncoder.getPosition();
    }

    /**
     * intake with not intaking position prevent
     */
    public Command intake(boolean isIntake) {
        return Intake(isIntake)
            .beforeStarting(elevate(ReefHeight.L0).onlyIf(() -> isIntake));
    }

    private Command Intake(boolean isInTake) {
        return runEnd(
                () -> ShooterMotor.set(isInTake ? 0.3 : 0.5),
                () -> ShooterMotor.stopMotor());
    }

    public ReefHeight getHeight() {
        if (Math.abs(getHeightPrecise() - ReefHeight.L0.getHeight()) < 3)
            return ReefHeight.L0;
        else if (Math.abs(getHeightPrecise() - ReefHeight.L1.getHeight()) < 3)
            return ReefHeight.L1;
        else if (Math.abs(getHeightPrecise() - ReefHeight.L2.getHeight()) < 3)
            return ReefHeight.L2;
        else if (Math.abs(getHeightPrecise() - ReefHeight.L3.getHeight()) < 3)
            return ReefHeight.L3;
        else
            return ReefHeight.L0;
    }

    public Command seedPosition() {
        return runOnce(() -> {
            MotionEncoder.setPosition(0);
        });
    }

    @Override
    public void periodic() {
        ElevatorPosition.accept(getHeightPrecise());
        ReefHeightPosition.accept(getHeight().toString());
        SmartDashboard.putNumber("ElevatorVelocity", MotionEncoder.getVelocity());
        SmartDashboard.putNumber("ShooterAmps", ShooterMotor.getOutputCurrent());

        if (MotionEncoder.getPosition() < -10.0) {
            LeftMotor.stopMotor();
        }
    }
}