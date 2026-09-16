package frc.robot.subsystems.vision.poseobservers;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

public record PoseObservation(
    Pose2d estimatedPosition, 
    Matrix<N3, N1> poseEstimationStdDevs, 
    double detectionTimestamp) {}