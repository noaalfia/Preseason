package frc.robot.subsystems.vision.limelight;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.Constants.VisionConstants;


public class StdDevsCalculator {

    protected double detectionDistanceCutoffMultiTag = 8;
    protected double detectionDistanceCutoffOneTag = 4;
    protected double stdDevPerMeterSquaredOneTag = 0.01;
    protected double stdDevPerMeterSquaredMultipleTags = 0.00000173;

    public static final double stdDevRotationMultiplier = 0.5;

    public Matrix<N3,N1> calculateStdDevsMT1(int detectedTagsCount, double averageTargetDistance) {
        double stdDevXY;
        double stdDevRotation;

        stdDevXY = 0.000101217 * Math.pow(5.21161, averageTargetDistance) + 0.004;
        stdDevRotation = stdDevRotationMultiplier * stdDevXY;

        if ((detectedTagsCount == 1 && averageTargetDistance < detectionDistanceCutoffOneTag) ||
            (detectedTagsCount > 1 && averageTargetDistance < detectionDistanceCutoffMultiTag)) {
            return VecBuilder.fill(stdDevXY, stdDevXY, stdDevRotation);
        }

        return VecBuilder.fill(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
    }

    public Matrix<N3, N1> calculateSTDDevsMT2(int detectedTagsCount, double averageTargetDistance) {
    double stdDevXY = 0.0000843514 * Math.pow(3.75395, averageTargetDistance) + 0.004;
    stdDevXY *= 2;
    double stdDevRotation = VisionConstants.STD_DEVS_ROTATION_MT2; 

    if (detectedTagsCount > 1 && averageTargetDistance < detectionDistanceCutoffMultiTag) {
        return VecBuilder.fill(VisionConstants.STDDEV_MULTITAG_MULTIPLIER*stdDevXY, VisionConstants.STDDEV_MULTITAG_MULTIPLIER*stdDevXY, stdDevRotation);
    }

    if (detectedTagsCount > 0 && averageTargetDistance < detectionDistanceCutoffOneTag) {
        return VecBuilder.fill(stdDevXY, stdDevXY, stdDevRotation);
    }

    return VecBuilder.fill(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
}
}