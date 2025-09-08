package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Drivetrain.CommandSwerveDrivetrain;
import frc.robot.Drivetrain.TunerConstants;
import frc.robot.Elevator.Elevator;
import frc.robot.Elevator.Constants.ReefHeight;

public class RobotContainer {
    public CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public Elevator elevator = new Elevator();
//     public PS5Controller joystick = new PS5Controller(0);
    public XboxController joystick = new XboxController(0);
    public Telemetry telemetry = new Telemetry(TunerConstants.kSpeedAt12Volts.in(MetersPerSecond));

    public double SpeedMode = 0.6;
    public boolean isPID = false;
    public SendableChooser<Command> autochChooser = AutoBuilder.buildAutoChooser();

    private SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(TunerConstants.kSpeedAt12Volts.times(0.08))
            .withRotationalDeadband(TunerConstants.kMaxOmega.times(0.08))
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withSteerRequestType(SteerRequestType.Position);

    public RobotContainer() {
        regPPCommand();
        drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> drive
                .withVelocityX(TunerConstants.kSpeedAt12Volts.times(SpeedMode * joystick.getLeftY()))
                .withVelocityY(TunerConstants.kSpeedAt12Volts.times(SpeedMode * joystick.getLeftX() * (isPID ? 0 : 1)))
                .withRotationalRate(TunerConstants.kMaxOmega.times(-joystick.getRightX()))));
        configureBindings();
        SmartDashboard.putData("AutoChooser", autochChooser);
    }

    public void configureBindings() {
        // new Trigger(() -> joystick.getL1Button()).and(() -> SpeedMode > 0)
        //         .onTrue(Commands.runOnce(() -> SpeedMode -= 0.1));
        // new Trigger(() -> joystick.getR1Button()).and(() -> SpeedMode < 1)
        //         .onTrue(Commands.runOnce(() -> SpeedMode += 0.1));
        // new Trigger(() -> joystick.getTouchpadButton())
        //         .onTrue(Commands.runOnce(() -> drivetrain.seedFieldCentric()).ignoringDisable(true));
        // new Trigger(() -> joystick.getSquareButton())
        //         .onTrue(elevator.elevate(ReefHeight.L0));
        // new Trigger(() -> joystick.getCrossButton())
        //         .onTrue(elevator.elevate(ReefHeight.L1));
        // new Trigger(() -> joystick.getCircleButton())
        //         .onTrue(elevator.elevate(ReefHeight.L2));
        // new Trigger(() -> joystick.getTriangleButton())
        //         .onTrue(elevator.elevate(ReefHeight.L3));
        // new Trigger(() -> joystick.getL2Button())
        //         .whileTrue(elevator.intake(true));
        // new Trigger(() -> joystick.getR2Button())
        //         .whileTrue(elevator.intake(false));
        // new Trigger(() -> joystick.getOptionsButton())
        //         .onTrue(elevator.seedPosition().ignoringDisable(true));

        new Trigger(() -> joystick.getXButton())
                .onTrue(elevator.elevate(ReefHeight.L0));
        new Trigger(() -> joystick.getAButton())
                .onTrue(elevator.elevate(ReefHeight.L1));
        new Trigger(() -> joystick.getBButton())
                .onTrue(elevator.elevate(ReefHeight.L2));
        new Trigger(() -> joystick.getYButton())
                .onTrue(elevator.elevate(ReefHeight.L3));
        new Trigger(() -> joystick.getLeftTriggerAxis() > 0.5)
                .whileTrue(elevator.intake(true));
        new Trigger(() -> joystick.getRightTriggerAxis() > 0.5)
                .whileTrue(elevator.intake(false));

        drivetrain.registerTelemetry(telemetry::telemeterize);
    }

    public void regPPCommand() {
        NamedCommands.registerCommand("IntakeMode", elevator.elevate(ReefHeight.L0));
        NamedCommands.registerCommand("LiftToL1", elevator.elevate(ReefHeight.L1));
        NamedCommands.registerCommand("Intake", elevator.intake(true));
        NamedCommands.registerCommand("OutTake", elevator.intake(false));
    }

    public Command getAutonomousCommand() {
        return AutoBuilder.buildAuto("TestGameAuto");
    }
}
