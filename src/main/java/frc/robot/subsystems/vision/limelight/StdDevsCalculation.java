package frc.robot.subsystems.vision.limelight;

import java.util.logging.Logger;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

@FunctionalInterface
public interface StdDevsCalculation {
    Matrix<N3, N1> calculateStdDevs(int detectedTagsCount, double averageTargetDistance);





    
}
