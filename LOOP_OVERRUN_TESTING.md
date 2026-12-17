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
