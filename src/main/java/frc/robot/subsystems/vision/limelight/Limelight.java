package frc.robot.subsystems.vision.limelight;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.subsystems.vision.limelight.LimelightIO.LimelightInputs;
import frc.robot.subsystems.vision.poseobservers.PoseObservation;
import frc.robot.subsystems.vision.poseobservers.PoseObserver;

public class Limelight implements PoseObserver {

    private final StdDevsCalculation stdDevsCalculation;
    private final LimelightIOGeneric limelightIOGeneric;
    private LimelightInputsAutoLogged inputs = new LimelightInputsAutoLogged();

    public Limelight(LimelightIOGeneric limelightIOGeneric, StdDevsCalculation stdDevsCalculation) {
        this.stdDevsCalculation = stdDevsCalculation;
        this.limelightIOGeneric = limelightIOGeneric;
    }

    @Override
    public PoseObservation getPoseObservation() {
        
        limelightIOGeneric.updateInputs(inputs);
        Logger.processInputs(limelightIOGeneric.getCameraName(), inputs);

        Matrix<N3, N1> megaTag1StdDevs = stdDevsCalculation.calculateStdDevs(
            inputs.detectedTagCount,
            inputs.averageTargetDistance
        );

        return new PoseObservation(
            inputs.estimatedPositionMT1, 
            megaTag1StdDevs, 
            inputs.detectionTimestamp
        );
    }
}
