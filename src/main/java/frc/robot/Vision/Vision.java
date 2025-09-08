package frc.robot.Vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;

public interface Vision {
    Pose2d getPose();
    Transform3d[] getTargets();
    void update(Pose2d pose);
}