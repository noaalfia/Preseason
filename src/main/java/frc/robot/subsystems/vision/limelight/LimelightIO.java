package frc.robot.subsystems.vision.limelight;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;

public interface LimelightIO {

    default String getCameraName() {
        return "camera";
    }
    
    @AutoLog
    public class LimelightInputs {
        public boolean hasTargets = false;
        public Pose2d estimatedPositionMT1 = new Pose2d();
        public Pose2d estimatedPositionMT2 = new Pose2d();
        public double detectionTimestamp  = 0;
        public double averageTargetDistance = 0;
        public int detectedTagCount = 0;
        public int detectedTagsID = -1;
        public double calculatedReefDistance = 0;
    }   
    
    default void updateInputs(LimelightInputsAutoLogged inputs) {}
} 