package frc.robot.subsystems.Dashboard;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.DriverStation;

public class DashboardManager extends SubsystemBase {

    private TeleopStage stage = TeleopStage.STAGE1;
    private int stageCount = 0;
    public DashboardManager() {}

    @Override
    public void periodic() {
        String currentAlliance = DriverStation.getAlliance().isPresent() ? DriverStation.getAlliance().get().name().substring(0,1) : "Uknown";
        String winningAlliance = DriverStation.getGameSpecificMessage();  
        String allianceState = "INACTIVE";
        
        double matchTime = DriverStation.getMatchTime();
        double gameTime = 130 - matchTime -(25 * stageCount);

        SmartDashboard.putNumber("Stage Time", gameTime);

        if(gameTime > 0 && gameTime < 130 && DriverStation.isTeleop() && stageCount < 3) {
            if (gameTime > 25 && !stage.equals(TeleopStage.STAGE4)) {
                stageCount++;
                stage = TeleopStage.values()[stage.ordinal() + 1];
            } else if(gameTime > 25 && stage.equals(TeleopStage.STAGE4)) {
                stage = TeleopStage.ENDGAME;
            }

            boolean isEvenStage = (stage == TeleopStage.STAGE2 || stage == TeleopStage.STAGE4);

            if (isEvenStage) {
                allianceState = allianceState.equals("INACTIVE") ? "ACTIVE" : "INACTIVE";
            }
        }
        
        SmartDashboard.putString("Current Alliance", currentAlliance);
        SmartDashboard.putBoolean("Current Alliance Color", currentAlliance.equals("R"));
        SmartDashboard.putString("Match Time", String.format("%.2f", matchTime));
        SmartDashboard.putString("Alliance State", allianceState);
        SmartDashboard.putNumber("Previous Stage", stageCount);

    }

    private enum TeleopStage {
        STAGE1,
        STAGE2,
        STAGE3,
        STAGE4,
        ENDGAME;
    }
}