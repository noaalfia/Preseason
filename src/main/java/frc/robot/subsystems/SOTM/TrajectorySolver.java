package frc.robot.subsystems.SOTM;

import frc.robot.Constants.SOTMConstants;
import frc.robot.AimAtPose;
import frc.robot.FieldConstants;

/** Calculates hood angle and flywheel velocity using RK4 trajectory simulation. */
public class TrajectorySolver {
    public static boolean FIXED_ANGLE_ENABLED = false;
    public static double FIXED_ANGLE = SOTMConstants.SOLVER_FIXED_ANGLE_DEBUG;

    public double getAngle(double distanceToCenter) {
        if (FIXED_ANGLE_ENABLED) {
            return FIXED_ANGLE;
        }

        return getAngleForDistance(distanceToCenter);
    }

    public double calculateVelocity(double distance) {
        if (FIXED_ANGLE_ENABLED) {
            return solveVelocity(distance, FIXED_ANGLE);
        }

        return solveVelocity(distance, getAngleForDistance(distance));
    }

    public double calculateFlywheelVelocityForAngle(double distance, double angle) {
        return solveVelocity(distance, angle);

    }

    public double calculateFlywheelVelocity(double distance) {
        return solveVelocity(distance, getAngleForDistance(distance));

    }

    private double solveVelocity(double distance, double angle) {
        double vLow = SOTMConstants.MIN_FLYWHEEL_VEL;
        double hLow = simulateHeight(angle, vLow, distance) - FieldConstants.Hub.topCenterPoint.getZ();

        double vHigh = SOTMConstants.MAX_FLYWHEEL_VEL;
        double hHigh = simulateHeight(angle, vHigh, distance) - FieldConstants.Hub.topCenterPoint.getZ();

        if (hLow > 0 || hHigh < 0) {
            return (vLow + vHigh) / 2.0;
        }

        double vGuess = vLow;
        double hGuess = 0;

        for (int i = 0; i < SOTMConstants.SOLVER_ITERATION_COUNT; i++) {
            vGuess = vLow - (hLow * (vHigh - vLow) / (hHigh - hLow));
            hGuess = simulateHeight(angle, vGuess, distance) - FieldConstants.Hub.topCenterPoint.getZ();

            if (Math.abs(hGuess) < SOTMConstants.SOLVER_HEIGHT_TOLERANCE) {
                return vGuess;
            }

            if (hGuess < 0) {
                vLow = vGuess;
                hLow = hGuess;
            } else {
                vHigh = vGuess;
                hHigh = hGuess;
            }
        }

        return vGuess;
    }

    public double getAngleForDistance(double distanceToCenter) {
        // double d = Math.max(0, distanceToCenter - SOTMConstants.HUB_SIZE / 2.0);
        // float[][] table = SOTMConstants.ANGLE_TABLE;

        // if (d <= table[0][0]) {
        //     return table[0][1];
        // }

        // if (d >= table[table.length - 1][0]) {
        //     return table[table.length - 1][1];
        // }

        // for (int i = 0; i < table.length - 1; i++) {
        //     double d1 = table[i][0], a1 = table[i][1];
        //     double d2 = table[i + 1][0], a2 = table[i + 1][1];

        //     if (d >= d1 && d <= d2) {
        //         double t = (d - d1) / (d2 - d1);
        //         return a1 + (a2 - a1) * t;
        //     }

        // }
        // return 55.0;
        return AimAtPose.getHoodAngleFromDistance(distanceToCenter);

    }

    /** RK4 (Runge-Kutta 4th order) trajectory simulation. */
    private double simulateHeight(double angleDeg, double exitVel, double targetDist) {
        double angleRad = Math.toRadians(angleDeg);
        double px = 0, py = SOTMConstants.SHOOTER_OFFSET_UP;
        double vx = exitVel * Math.cos(angleRad);
        double vy = exitVel * Math.sin(angleRad);

        double dt = SOTMConstants.SOLVER_DT;
        for (double t = 0; t < 5.0; t += dt) {
            double prevPx = px, prevPy = py;

            double[] k1 = getAcceleration(vx, vy);
            double[] k2 = getAcceleration(vx + k1[0] * dt * 0.5, vy + k1[1] * dt * 0.5);
            double[] k3 = getAcceleration(vx + k2[0] * dt * 0.5, vy + k2[1] * dt * 0.5);
            double[] k4 = getAcceleration(vx + k3[0] * dt, vy + k3[1] * dt);

            double ax = (k1[0] + 2*k2[0] + 2*k3[0] + k4[0]) / 6.0;
            double ay = (k1[1] + 2*k2[1] + 2*k3[1] + k4[1]) / 6.0;

            vx += ax * dt;
            vy += ay * dt;
            px += vx * dt;
            py += vy * dt;

            if (px >= targetDist) {
                if (px - prevPx < 0.00001) return py;
                double fraction = (targetDist - prevPx) / (px - prevPx);
                return prevPy + fraction * (py - prevPy);
            }

            if (py < 0 && vy < 0) {
                return -1;
            }
        }
        return -1;
    }

    private double[] getAcceleration(double vx, double vy) {
        double speed = Math.hypot(vx, vy);
        if (speed < 0.01) {
            return new double[]{0, -SOTMConstants.GRAVITY};
        }

        double dragMag = SOTMConstants.K_DRAG * speed * speed / SOTMConstants.BALL_MASS;
        double liftMag = SOTMConstants.K_LIFT * speed * speed / SOTMConstants.BALL_MASS;

        double ax = -dragMag * (vx / speed);
        double ay = -SOTMConstants.GRAVITY - dragMag * (vy / speed) + liftMag * Math.abs(vx) / speed;

        return new double[]{ax, ay};

    }

}
