package frc.robot.Vision;

import java.util.List;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class RealVision extends SubsystemBase implements Vision{
    public PhotonCamera DriverCamera, LocalizationCam;
    public PhotonPoseEstimator poseEstimator;
    public StructPublisher<Pose3d> RawPose3d;
    public StructArrayPublisher<Transform3d> VisionTarget;

    public RealVision() {
        DriverCamera = new PhotonCamera(Constants.kDriverCamera);
        LocalizationCam = new PhotonCamera(Constants.kLocalizationCamera);
        poseEstimator = new PhotonPoseEstimator(Constants.FieldLayout, Constants.poseStrategy,
                new Transform3d(Constants.CameraPosition.toMatrix()));

        DriverCamera.setDriverMode(true);
        RawPose3d = NetworkTableInstance.getDefault().getStructTopic("Vision/RawPose3d", Pose3d.struct).publish();
        VisionTarget = NetworkTableInstance.getDefault().getStructArrayTopic("Vision/Targets", Transform3d.struct).publish();
        VisionTarget.accept(null);
    }

    @Override
    public Pose2d getPose() {
        if (!LocalizationCam.isConnected())
            return null;
        else {
            var results = LocalizationCam.getAllUnreadResults();
            try {
                Pose3d pose = poseEstimator.update(results.get(results.size() - 1)).orElseThrow().estimatedPose;
                RawPose3d.accept(pose);
                return pose.toPose2d();
            } catch (Exception e) {
                return null;
            }
        }
    }

    @Override
    public Transform3d[] getTargets(){
        List<Transform3d> tags = List.of();
        if (!LocalizationCam.isConnected())
            return null;
        else {
            var results = LocalizationCam.getAllUnreadResults();
            try {
                for(var target : results.get(results.size()-1).targets){
                    tags.add(target.getBestCameraToTarget());
                }
                return tags.toArray(Transform3d[]::new);
            } catch (Exception e) {
                return null;
            }
        }
    }

    @Override
    public void update(Pose2d pose){}

    @Override
    public void periodic(){
        VisionTarget.accept(getTargets());
    }
}
