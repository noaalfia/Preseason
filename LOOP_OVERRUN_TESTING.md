# Finding the loop overrun – test branches

`main` = the full code (the latest state of the `2026-Offseason` branch).

Each test branch is built on `base/empty`. All the code files exist in it (so everything compiles), **but the only file that changes is `RobotContainer.java`**,
and it creates only what is being tested. Code that isn't created – doesn't run, so it can't cause a loop overrun.

| Branch | What runs |
|---|---|
| `base/empty` | Nothing. Only Robot.java + AdvantageKit logging |
| `test/limelight-only` | Only the limelights (polled every loop, no swerve) |
| `test/swerve-only` | Only swerve (CTRE + PathPlanner AutoBuilder), no limelights |
| `test/swerve-with-limelight` | Swerve + limelights, like the original |
| `test/swerve-sotm` | Swerve (no limelights) + SOTM |
| `test/indexer` | Only Indexer |
| `test/shooter` | Only Shooter |
| `test/intake` | Only Intake |
| `test/intake-shoulder` | Only IntakeShoulder |
| `test/hood` | Only Hood |
| `test/all-mechanisms` | All 5 mechanisms together, no swerve |
| `test/dashboard` | Only DashboardManager |

## Recommended order
1. `base/empty` – if there's an overrun here too, the problem is in Robot.java / logging and not in a subsystem.
2. Each branch on its own, and watch the Driver Station for `Loop time of 0.02s overrun` messages,
   plus the per-subsystem timing breakdown that the CommandScheduler prints (`SubsystemName.periodic(): X.XXXs`).
3. If no single branch overruns but `main` does – it's the combination (CAN load / logging volume). Then try `test/all-mechanisms` and `test/swerve-with-limelight`.

To test a combination: create a branch from `base/empty` and merge in the RobotContainer lines from the relevant branches.

## Simulation-only test (SimLoopTest)
`SimLoopTest.java` runs **only in simulation** (on the real robot it does nothing). It enables the robot in teleop, measures every loop, prints a summary and exits.

- Every branch: `bash sim-loop-test.sh 20` (Linux/Mac/Git Bash)
- One branch on Windows (PowerShell): `$env:SIM_LOOP_TEST_SECONDS=20; ./gradlew simulateJava`

In simulation Robot.java turns off timing, so loops run back to back and you can see how much each one really costs.

### First results (Linux computer, 20 seconds per branch)
| Branch | Average full loop | Average scheduler | Max loop |
|---|---|---|---|
| base/empty | 0.04ms | 0.00ms | 5.70ms |
| test/dashboard | 0.05ms | 0.01ms | 7.01ms |
| test/indexer / shooter / intake / hood / intake-shoulder | 0.05–0.06ms | 0.01ms | 4–11ms |
| test/all-mechanisms | 0.08ms | 0.04ms | 5.72ms |
| test/limelight-only | 0.07ms | 0.03ms | 6.12ms |
| test/swerve-only | 0.22ms | 0.01ms | 8.90ms |
| test/swerve-with-limelight | 0.23ms | 0.04ms | 7.05ms |
| test/swerve-sotm | 0.34ms | 0.14ms | 8.88ms |
| main (everything) | 0.47ms | 0.24ms | 11.77ms |

No branch went over 20ms in simulation. What we learn from this:
- The heaviest part in **code** is swerve (mostly logging and the CTRE sim) and SOTM above it. Mechanisms and limelight are light.
- The robot computer (roboRIO) is many times slower than a PC, and in simulation there are no real CAN calls and no data from the limelight.
  So a loop that takes 0.5ms with 11ms spikes here can definitely overrun on the robot. Use the simulation for **comparing** branches, and use the robot for the final answer.
