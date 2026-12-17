package frc.robot.subsystems.vision.limelight;

import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.stream.Collectors;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.vision.limelight.LimelightHelpers.PoseEstimate;
import frc.robot.subsystems.vision.limelight.LimelightHelpers.RawDetection;

public class LimelightIOGeneric implements LimelightIO {

    protected final String cameraName;

    LimelightHelpers.PoseEstimate poseEstimate = new LimelightHelpers.PoseEstimate();
    LimelightHelpers.PoseEstimate poseEstimateMT2 = new LimelightHelpers.PoseEstimate();

    // private final AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark);

    public LimelightIOGeneric(String cameraName) { 
        this.cameraName = cameraName;

        updatePoseEstimate();
        updatePoseEstimateMT2();
    }

    public String getCameraName() {
        return cameraName;
    }

    void updatePoseEstimate(){

        poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(cameraName);
        
        if(poseEstimate == null) {
            poseEstimate = new LimelightHelpers.PoseEstimate();
        }


    }

    void updatePoseEstimateMT2(){

        poseEstimateMT2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(cameraName);
        
        if(poseEstimateMT2 == null) {
            poseEstimateMT2 = new LimelightHelpers.PoseEstimate();
        }
    }

    private Pose2d getEstimatedPositionMT1() {
        return poseEstimate.pose;
    }

    private Pose2d getEstimatedPositionMT2() {
        return poseEstimateMT2.pose;
    }

    private double getDetectionTimestamp() {
        return poseEstimate.timestampSeconds;
    }

    private int getTargetCount() {
        return poseEstimate.tagCount;
    }
    
    private double getTargetAverageDistance() {
        return poseEstimate.avgTagDist;
    }

    private boolean hasTargets() {
        return LimelightHelpers.getTV(cameraName);
    }

    public void setMode() {
        LimelightHelpers.SetIMUMode(cameraName, 0);
    }

    public void setRobotOrientation(Rotation2d robotYaw) {
        LimelightHelpers.SetRobotOrientation(
                cameraName,
                robotYaw.getDegrees(),
                0,
                0,
                0,
                0,
                0
        );
    }

    

    public void updateInputs(LimelightInputsAutoLogged inputs) {

        updatePoseEstimate();
        updatePoseEstimateMT2();

        inputs.estimatedPositionMT1 = getEstimatedPositionMT1();
        inputs.estimatedPositionMT2 = getEstimatedPositionMT2();
        inputs.detectionTimestamp = getDetectionTimestamp();
        inputs.hasTargets = hasTargets();
        inputs.averageTargetDistance = getTargetAverageDistance();
        inputs.detectedTagCount = getTargetCount();
        // inputs.detectedTagsID = (int) LimelightHelpers.getFiducialID(cameraName);
        
        // fieldLayout.getTagPose(inputs.detectedTagsID).ifPresent(pose -> {
        //     Logger.recordOutput(cameraName + "/MT2  Pose to Tag", inputs.estimatedPositionMT2.minus(pose.toPose2d()));
        // });
    }
    
}
