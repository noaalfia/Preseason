package frc.robot.subsystems.vision.limelight;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.AutoLog;


import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.subsystems.vision.limelight.LimelightIO.LimelightInputs;
import frc.robot.subsystems.vision.poseobservers.PoseObservation;
import frc.robot.subsystems.vision.poseobservers.PoseObserver;

public class LimelightMT2 implements PoseObserver{

    private final StdDevsCalculation stdDevsCalculation;
    private final LimelightIOGeneric limelightIOGeneric;
    private final Supplier<Rotation2d> robotYaw;

    private LimelightInputsAutoLogged inputs = new LimelightInputsAutoLogged();
    
    public LimelightMT2(LimelightIOGeneric limelightIOGeneric, StdDevsCalculation stdDevsCalculation, Supplier<Rotation2d> robotYaw) {
        this.stdDevsCalculation = stdDevsCalculation;
        this.limelightIOGeneric = limelightIOGeneric;
        this.robotYaw = robotYaw;
        limelightIOGeneric.setMode();
    }

    @Override
    public PoseObservation getPoseObservation() {

        limelightIOGeneric.updateInputs(inputs);
        Logger.processInputs(limelightIOGeneric.getCameraName(), inputs);
        limelightIOGeneric.setRobotOrientation(robotYaw.get());

        Matrix<N3, N1> megaTag2StdDevs = stdDevsCalculation.calculateStdDevs(
            inputs.detectedTagCount,
            inputs.averageTargetDistance
        );

        return new PoseObservation(
            inputs.estimatedPositionMT2, 
            megaTag2StdDevs, 
            inputs.detectionTimestamp
        );
    }
    
}
