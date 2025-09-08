package frc.robot.Vision;

import java.util.concurrent.Flow.Publisher;

import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SimVision extends SubsystemBase implements Vision{
    public VisionSystemSim visionSystemSim;
    private PhotonCameraSim cameraSim;
    public Publisher<Field2d> FieldPublish;

    public SimVision(){
        cameraSim = new PhotonCameraSim(new PhotonCamera(Constants.kLocalizationCamera), SimCameraProperties.LL2_1280_720());
        visionSystemSim = new VisionSystemSim("PhotonSim");
        visionSystemSim.addCamera(cameraSim, new Transform3d(Constants.CameraPosition.toMatrix()));
        visionSystemSim.addAprilTags(AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark));
        cameraSim.enableDrawWireframe(true);
        SmartDashboard.putData("VisionDebugField",visionSystemSim.getDebugField());
    }

    @Override
    public Pose2d getPose(){
        return null;
    }

    @Override
    public Transform3d[] getTargets(){
        return null;
    }

    @Override
    public void update(Pose2d pose){
        visionSystemSim.update(pose);
    }
}
