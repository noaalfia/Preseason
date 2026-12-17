package frc.robot.subsystems.SOTM;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.SOTMConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * Predicts ball trajectories for AdvantageScope visualization.
 */
public class TrajectoryPredictor {
    private static final double DT = SOTMConstants.PREDICTION_DT;
    private static final double MAX_TIME = SOTMConstants.PREDICTION_MAX_TIME;
    private static final int MAX_POINTS = SOTMConstants.PREDICTION_MAX_POINTS;

    private static final TrajectorySolver solver = new TrajectorySolver();

    public static Pose3d[] withMotionComp(Pose2d robotPose, ChassisSpeeds speeds, ShooterState state) {
        Translation3d exitPos = getExitPosition(robotPose, state.targetHeading);

        double hoodRad = Math.toRadians(state.hoodAngleDeg);
        double horizVel = state.flywheelVelMs * Math.cos(hoodRad);
        double vertVel = state.flywheelVelMs * Math.sin(hoodRad);

        double vx = horizVel * state.targetHeading.getCos() + speeds.vxMetersPerSecond;
        double vy = horizVel * state.targetHeading.getSin() + speeds.vyMetersPerSecond;

        return simulate(exitPos, vx, vy, vertVel);
    }

    public static Pose3d[] withoutMotionComp(Pose2d robotPose, ChassisSpeeds speeds) {
        Translation2d hubPos = SOTMCalculator.getTARGET();
        Rotation2d directAngle = hubPos.minus(robotPose.getTranslation()).getAngle();
        Translation3d exitPos = getExitPosition(robotPose, directAngle);

        double distance = robotPose.getTranslation().getDistance(hubPos);
        double hoodAngle = solver.getAngle(distance);
        double flywheelVel = ShooterConfig.AUTO_FLYWHEEL_ENABLED
            ? solver.calculateVelocity(distance)
            : ShooterConfig.MANUAL_FLYWHEEL_VEL;

        double hoodRad = Math.toRadians(hoodAngle);
        double horizVel = flywheelVel * Math.cos(hoodRad);
        double vertVel = flywheelVel * Math.sin(hoodRad);

        double vx = horizVel * directAngle.getCos() + speeds.vxMetersPerSecond;
        double vy = horizVel * directAngle.getSin() + speeds.vyMetersPerSecond;

        return simulate(exitPos, vx, vy, vertVel);
    }

    private static Translation3d getExitPosition(Pose2d robotPose, Rotation2d heading) {
        Translation2d pos2d = robotPose.getTranslation()
            .plus(new Translation2d(SOTMConstants.SHOOTER_OFFSET_FORWARD, heading));
        return new Translation3d(pos2d.getX(), pos2d.getY(), SOTMConstants.SHOOTER_OFFSET_UP);
    }

    private static Pose3d[] simulate(Translation3d start, double vx, double vy, double vz) {
        List<Pose3d> points = new ArrayList<>();

        double px = start.getX(), py = start.getY(), pz = start.getZ();
        points.add(new Pose3d(px, py, pz, new Rotation3d()));

        for (double t = 0; t < MAX_TIME && points.size() < MAX_POINTS; t += DT) {
            double[] k1 = accel(vx, vy, vz);
            double[] k2 = accel(vx + k1[0] * DT * 0.5, vy + k1[1] * DT * 0.5, vz + k1[2] * DT * 0.5);
            double[] k3 = accel(vx + k2[0] * DT * 0.5, vy + k2[1] * DT * 0.5, vz + k2[2] * DT * 0.5);
            double[] k4 = accel(vx + k3[0] * DT, vy + k3[1] * DT, vz + k3[2] * DT);

            double ax = (k1[0] + 2*k2[0] + 2*k3[0] + k4[0]) / 6.0;
            double ay = (k1[1] + 2*k2[1] + 2*k3[1] + k4[1]) / 6.0;
            double az = (k1[2] + 2*k2[2] + 2*k3[2] + k4[2]) / 6.0;

            vx += ax * DT;
            vy += ay * DT;
            vz += az * DT;
            px += vx * DT;
            py += vy * DT;
            pz += vz * DT;

            if (pz < 0) {
                break;
            }

            points.add(new Pose3d(px, py, pz, new Rotation3d()));
        }

        return points.toArray(new Pose3d[0]);
    }

    private static double[] accel(double vx, double vy, double vz) {
        double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);

        if (speed < 0.01) {
            return new double[]{0, 0, -SOTMConstants.GRAVITY};
        }

        double drag = SOTMConstants.K_DRAG * speed * speed / SOTMConstants.BALL_MASS;
        double lift = SOTMConstants.K_LIFT * speed * speed / SOTMConstants.BALL_MASS;
        double horizSpeed = Math.hypot(vx, vy);

        return new double[]{
            -drag * (vx / speed),
            -drag * (vy / speed),
            -SOTMConstants.GRAVITY - drag * (vz / speed) + lift * horizSpeed / speed
        };

    }

}
