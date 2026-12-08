package frc.robot.subsystems.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

import org.photonvision.PhotonPoseEstimator;

public class VisionConstants {

    public static final PhotonPoseEstimator.PoseStrategy MAIN_STRATEGY =
            PhotonPoseEstimator.PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR;

    public static final PhotonPoseEstimator.PoseStrategy FALLBACK_STRATEGY =
            PhotonPoseEstimator.PoseStrategy.LOWEST_AMBIGUITY;

    // The current season's field: WPILib points kDefaultField at the new game's layout every year.
    public static final AprilTagFieldLayout FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

    public static final double maxHeightDeviation = 0.1;
    public static final double maxMultiAmbiguity = 0.2;
    public static final double maxSingleAmbiguity = 0.2;
    public static final double maxDistanceFromTargetSingle = 2.5;
    public static final double maxDistanceFromTargetMulti = 2; // If there is a season where you can see one tag real close and one far fix this.

    public enum CameraConstants{
        FRONT_CAMERA("Front Camera",
            new Transform3d(
                0.11143, 0.221, 0.52,
                //0.13,0.32,0.52,
                //0,7,16
                new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-8), Units.degreesToRadians(-10))),
                0.2, 999),

       POINTING_OUT_CAMERA("Right Camera", //mounted on the right side, pointing backwards
           new Transform3d(
               0.23554, -0.26835, 0.47246,
               new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-10), Units.degreesToRadians(0))),
               0.2, 999);

        public final String cameraName;
        public final double XYstdFactor;
        public final double thetaStdFactor;

        public final Transform3d robotToCamera;

        CameraConstants(String name, Transform3d robotToCamera, double xySTD, double thetaSTD){
            this.cameraName = name;
            this.robotToCamera = robotToCamera;
            this.XYstdFactor = xySTD;
            this.thetaStdFactor = thetaSTD;
        }

        @Override
        public String toString(){
            return cameraName;
        }
    }

}
