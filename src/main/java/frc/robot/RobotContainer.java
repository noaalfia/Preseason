package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Dashboard.DashboardManager;

/**
 * LOOP OVERRUN TEST BRANCH: test/dashboard
 * Only the DashboardManager.
 * This branch started from an empty project; only the files this test needs were copied in.
 */
public class RobotContainer {

    public RobotContainer() {
        createDashboard();
    }

    private DashboardManager dashboardManager;
    private void createDashboard() {
        dashboardManager = new DashboardManager();
    }

    public Command getAutonomousCommand() {
        return null;
    }
}
