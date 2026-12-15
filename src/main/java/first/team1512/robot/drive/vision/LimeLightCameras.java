package first.team1512.robot.drive.vision;

import org.wpilib.math.geometry.Rotation2d;

import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;

public class LimeLightCameras {
    Limelight camera;

    public LimeLightCameras() {
        PoseEstimateConfig mt1Config = PoseEstimateConfig.defaultMT1()
            .withMinTagCount(1)
            .withMaxSingleTagAmbiguity(0.7) // MT1 needs low-ambiguity perspectives
            .withMaxSingleTagDistance(3.0) // Trust a single tag only within 3 m
            .withMaxAvgTagDistance(6.0) // With several tags, average distance under 6 m
            .withMinAvgTagArea(0.05)
            .withFieldBounds(16.541, 8.069) // Reject estimates outside the field
            .withFieldBoundsMargin(0.5) // Allow 0.5 m past the field walls
            .withStdDevXY(0.5, 0.05, 2.0) // 0.5 base, minimum 0.05, maximum 2.0
            .withStdDevTheta(PoseEstimateConfig.UNTRUSTED, PoseEstimateConfig.UNTRUSTED, PoseEstimateConfig.UNTRUSTED) // Never fuse vision heading
            .withStdDevDistanceScaling(1.0, 0.0, 6.0) // Linear scaling
            .withStdDevTagCountDivision(0.5);

        PoseEstimateConfig mt2Config = PoseEstimateConfig.defaultMT2()
            .withMinTagCount(1)
            .withMaxSingleTagAmbiguity(1.0) // MT2 handles ambiguous perspectives, accept all
            .withMaxSingleTagDistance(0.0) // 0 disables this check
            .withMaxAvgTagDistance(8.0)
            .withMinAvgTagArea(0.02)
            .withFieldBounds(16.541, 8.069)
            .withFieldBoundsMargin(0.5)
            .withStdDevXY(0.3, 0.0001, 2.0)
            .withStdDevTheta(PoseEstimateConfig.UNTRUSTED, PoseEstimateConfig.UNTRUSTED, PoseEstimateConfig.UNTRUSTED)
            .withStdDevDistanceScaling(0.5, 0.0, 8.0) // Square root of distance for MT2
            .withStdDevTagCountDivision(0.5);

        camera = new Limelight(VisionConstants.LL1Name, VisionConstants.LL1Pose)
            .withPoseEstimateConfig_MT1(mt1Config)
            .withPoseEstimateConfig_MT2(mt2Config);

        camera.setUseSharedOrientation(true);
    }

    // only mt2 for now.

    public PoseEstimate[] periodic(Rotation2d heading) {
        Limelight.setSharedRobotOrientation(heading.getDegrees());
        return camera.readAcceptedPoseEstimates(PoseEstimateType.MT2_WPIBLUE);
    }
}
