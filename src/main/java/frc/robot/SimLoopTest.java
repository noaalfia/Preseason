package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;

/**
 * SIMULATION-ONLY loop time test. Does nothing on the real robot.
 *
 * Run:  ./gradlew simulateJava   with the environment variable SIM_LOOP_TEST_SECONDS=30
 * (or use sim-loop-test.sh, which does it for every branch).
 *
 * It enables the robot in teleop, lets the code run, measures every loop and prints a summary,
 * then exits. In simulation Robot.java turns off timing (setUseTiming(false)), so loops run back
 * to back and the time between two loops is the full cost of one loop (user code + logging).
 */
public final class SimLoopTest {
    private static final double LOOP_PERIOD_MS = 20.0;
    private static final double WARMUP_SECONDS = 5.0;

    private static boolean active = false;
    private static double testSeconds;
    private static long startNanos;
    private static long lastLoopStartNanos = 0;
    private static long userStartNanos;

    private static long loops = 0;
    private static double sumFullMs = 0, maxFullMs = 0, sumUserMs = 0, maxUserMs = 0;
    private static long fullOverruns = 0, userOverruns = 0;

    private SimLoopTest() {}

    /** Call once from the Robot constructor. */
    public static void startIfRequested() {
        String env = System.getenv("SIM_LOOP_TEST_SECONDS");
        if (!RobotBase.isSimulation() || env == null || env.isBlank()) {
            return;
        }
        testSeconds = Double.parseDouble(env.trim());
        active = true;
        startNanos = System.nanoTime();

        // Pretend a Driver Station is connected and the robot is enabled in teleop,
        // so default commands run like on the field.
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setTest(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        System.out.println("[SimLoopTest] running for " + testSeconds + "s (first " + WARMUP_SECONDS + "s ignored)");
    }

    /** Call at the start of robotPeriodic. */
    public static void loopStart() {
        if (!active) return;
        long now = System.nanoTime();
        double elapsed = (now - startNanos) / 1e9;

        if (lastLoopStartNanos != 0 && elapsed > WARMUP_SECONDS) {
            double fullMs = (now - lastLoopStartNanos) / 1e6;
            loops++;
            sumFullMs += fullMs;
            maxFullMs = Math.max(maxFullMs, fullMs);
            if (fullMs > LOOP_PERIOD_MS) fullOverruns++;
        }
        lastLoopStartNanos = now;

        // Keep the robot enabled (the sim DS can reset it)
        if (!DriverStationSim.getEnabled()) {
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
        }

        if (elapsed > testSeconds) {
            printAndExit();
        }
        userStartNanos = System.nanoTime();
    }

    /** Call at the end of robotPeriodic. */
    public static void loopEnd() {
        if (!active || loops == 0) return;
        double userMs = (System.nanoTime() - userStartNanos) / 1e6;
        sumUserMs += userMs;
        maxUserMs = Math.max(maxUserMs, userMs);
        if (userMs > LOOP_PERIOD_MS) userOverruns++;
    }

    private static void printAndExit() {
        System.out.println("[SimLoopTest] ===== RESULT =====");
        System.out.printf("[SimLoopTest] loops measured: %d%n", loops);
        if (loops > 0) {
            System.out.printf("[SimLoopTest] full loop  (code+logging): avg %.2f ms | max %.2f ms | over 20ms: %d (%.1f%%)%n",
                sumFullMs / loops, maxFullMs, fullOverruns, 100.0 * fullOverruns / loops);
            System.out.printf("[SimLoopTest] scheduler (subsystems+commands): avg %.2f ms | max %.2f ms | over 20ms: %d (%.1f%%)%n",
                sumUserMs / loops, maxUserMs, userOverruns, 100.0 * userOverruns / loops);
        }
        System.out.println("[SimLoopTest] ==================");
        System.out.flush();
        Runtime.getRuntime().halt(0);
    }
}
