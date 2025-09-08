package frc.robot.Auto;

import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.pathplanner.lib.path.PathConstraints;

import frc.robot.Drivetrain.TunerConstants;

public class Constants {
    public static final PathConstraints robotInfo = new PathConstraints(TunerConstants.kSpeedAt12Volts, MetersPerSecondPerSecond.of(9.8), RotationsPerSecond.of(2), DegreesPerSecondPerSecond.of(2920));
    
}
