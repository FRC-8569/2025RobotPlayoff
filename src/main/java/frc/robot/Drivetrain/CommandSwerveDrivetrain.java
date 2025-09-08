package frc.robot.Drivetrain;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveRequest.SysIdSwerveSteerGains;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Drivetrain.TunerConstants.TunerSwerveDrivetrain;
import frc.robot.Vision.RealVision;
import frc.robot.Vision.SimVision;
import frc.robot.Vision.Vision;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

/**
 * Class that extends the Phoenix 6 SwerveDrivetrain class and implements
 * Subsystem so it can easily be used in command-based projects.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private static final double kSimLoopPeriod = Milliseconds.of(5).in(Seconds);
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;
    public Vision vision;

    /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
    private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.kZero;
    /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
    private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
    /* Keep track if we've ever applied the operator perspective before or not */
    private boolean m_hasAppliedOperatorPerspective = false;

    private SwerveRequest.ApplyRobotSpeeds AutoDrive = new SwerveRequest.ApplyRobotSpeeds();
    private DoublePublisher[] CANCoderPositions;
    private StructPublisher<Pose2d> PhotonPose;
    private BooleanPublisher isPhotonUpdated;
    private Field2d field = new Field2d();

    private SysIdSwerveSteerGains SteerSysIDApply = new SysIdSwerveSteerGains();
    private SysIdRoutine SteerSysID = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Volts.of(7),
            null,
            state -> SignalLogger.writeString("SysIDSteer", state.toString())
        ), new SysIdRoutine.Mechanism(
            volts -> setControl(SteerSysIDApply.withVolts(volts)), 
            null, 
            this));

    public CommandSwerveDrivetrain(
            SwerveDrivetrainConstants drivetrainConstants,
            SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, modules);
        if (Utils.isSimulation()) {
            startSimThread();
        }

        autoInit();

        CANCoderPositions = new DoublePublisher[] {
                NetworkTableInstance.getDefault().getDoubleTopic("DriveState/debug/FLPosition").publish(),
                NetworkTableInstance.getDefault().getDoubleTopic("DriveState/debug/FRPosition").publish(),
                NetworkTableInstance.getDefault().getDoubleTopic("DriveState/debug/BLPosition").publish(),
                NetworkTableInstance.getDefault().getDoubleTopic("DriveState/debug/BRPosition").publish()
        };

        vision = Utils.isSimulation() ? new SimVision() : (NetworkTableInstance.getDefault().getTable("photonvision").getStringTopic("version").exists()) ? new RealVision() : null;
        PhotonPose = NetworkTableInstance.getDefault().getStructTopic("Vision/EstimatedPose", Pose2d.struct).publish();
        isPhotonUpdated = NetworkTableInstance.getDefault().getBooleanTopic("Vision/isPhotonUpdated").publish();
    }

    /**
     * Returns a command that applies the specified control request to this swerve
     * drivetrain.
     *
     * @param request Function returning the request to apply
     * @return Command to run
     */
    public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
        return run(() -> this.setControl(requestSupplier.get()));
    }
    
    public Command quasistatic(Direction direction){
        return SteerSysID.quasistatic(direction);
    }

    public Command dynamic(Direction direction){
        return SteerSysID.dynamic(direction);
    }

    @Override
    public void periodic() {
        if (!m_hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(allianceColor -> {
                setOperatorPerspectiveForward(
                        allianceColor == Alliance.Red
                                ? kRedAlliancePerspectiveRotation
                                : kBlueAlliancePerspectiveRotation);
                m_hasAppliedOperatorPerspective = true;
            });
        }

        for (int i = 0; i < CANCoderPositions.length; i++) {
            CANCoderPositions[i].accept(180.0 - getModule(i).getEncoder().getAbsolutePosition().getValue().in(Degrees));
        }

        field.setRobotPose(getState().Pose);
        if(vision != null && vision.getPose() != null){
            try{
                addVisionMeasurement(vision.getPose(), Utils.getCurrentTimeSeconds());
                PhotonPose.accept(vision.getPose());
                isPhotonUpdated.accept(true);
            }catch(Exception e){
               isPhotonUpdated.accept(false);
            }
            
        }
        vision.update(getState().Pose);
    }
    
    private void startSimThread(){
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        /* Run simulation at a faster rate so PID gains behave more reasonably */
        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;

            /* use the measured time delta, get battery voltage from WPILib */
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    public void autoInit() {
        try {
            AutoBuilder.configure(
                    () -> this.getState().Pose,
                    this::resetPose,
                    () -> this.getState().Speeds,
                    (speeds, ff) -> setControl(
                            AutoDrive
                                    .withSpeeds(speeds)
                                    .withDesaturateWheelSpeeds(true)
                                    .withWheelForceFeedforwardsX(ff.robotRelativeForcesX())
                                    .withWheelForceFeedforwardsY(ff.robotRelativeForcesY())),
                    new PPHolonomicDriveController(
                            new PIDConstants(4, 0, 0),
                            new PIDConstants(8, 0, 0.02)),
                    RobotConfig.fromGUISettings(),
                    () -> DriverStation.getAlliance().get() == Alliance.Red,
                    this);
        } catch (Exception e) {
            DriverStation.reportError("Fucked up at loading PathPlanner", e.getStackTrace());
        }
    }
}
