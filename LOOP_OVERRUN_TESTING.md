# Finding the loop overrun – test branches

`main` = the full code (the latest state of the `2026-Offseason` branch).

Each test branch is built on `base/empty` and contains **only the code files that this test needs**. Everything else has been deleted.
- `base/empty`: only `Main.java`, `Robot.java` (exactly like the original) and an empty `RobotContainer.java`.
- In the other branches, `RobotContainer.java` creates only what is being tested (the lines are copied from the original), plus the classes that code depends on.
- Branches without swerve: the PathPlanner files are deleted, and in `Constants.java` the line `MAX_SPEED` gets the number 5.10 directly (the same value as `TunerConstantsB.kSpeedAt12Volts`) so the whole drivetrain doesn't have to be pulled in.
- Branches with swerve also contain the limelight classes, because `Swerve.java` imports them. In `test/swerve-only` they are created with an empty list, so they don't run.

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
| `test/sim-mechanisms` | **Full code** (like main), but the 5 mechanisms always use the simulation (IOSim), even on the real robot. Swerve stays real |

## Recommended order
1. `base/empty` – if there's an overrun here too, the problem is in Robot.java / logging and not in a subsystem.
2. Each branch on its own, and watch the Driver Station for `Loop time of 0.02s overrun` messages,
   plus the per-subsystem timing breakdown that the CommandScheduler prints (`SubsystemName.periodic(): X.XXXs`).
3. If no single branch overruns but `main` does – it's the combination (CAN load / logging volume). Then try `test/all-mechanisms` and `test/swerve-with-limelight`.

To test a combination: merge the relevant branches (for example `git merge test/shooter` from inside `test/hood`) and resolve the conflict in RobotContainer.

## Testing the simulations (`test/sim-mechanisms`)
The code is like `main`, except that the Indexer, Shooter, Intake, IntakeShoulder and Hood always use the IOSim classes (pure math, no CAN communication) instead of IOTalonFX.
- **On the robot:** the mechanisms won't move (only swerve drives). If the loop overrun disappears here but exists on `main`, the problem is in the communication with the motors (IOTalonFX / CAN). If it stays, the problem is in the code or in the simulation calculations.
- **In simulation on a computer:** it behaves the same as `main`, and you can see the loop time in AdvantageScope under `LoggedRobot/FullCycleMS` and `LoggedRobot/UserCodeMS`.
