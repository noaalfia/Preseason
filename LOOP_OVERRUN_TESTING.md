# Finding the loop overrun – test branches

`main` = the full code (the latest state of the `2026-Offseason` branch from the Sycamore repo).

## How the branches are built
- **`base/empty`** – an empty project with its own history: WPILib build files, vendordeps, `Main.java` and `Robot.java` (exactly like the original) and an empty `RobotContainer.java`.
- **Every `test/*` branch** starts from `base/empty` and has **one** commit that copies in from the original code only the files that its test needs. The commit message lists the copied files.
- The files are copied **without changes**. The only exceptions:
  - `RobotContainer.java` – written for each test, and creates only what is being tested (the lines are copied from the original RobotContainer).
  - In branches **without swerve**, in `Constants.java` the line `MAX_SPEED` gets the number `5.10` directly (the same value as `TunerConstantsB.kSpeedAt12Volts`), because otherwise the whole drivetrain and the limelights would have to be copied in.
- Swerve uses TunerConstants **A** (`CURRENT_DRIVETRAIN = DrivetrainA` in Constants, the "Ryuk" CAN bus), like the original.

## The branches
| Branch | What's in it |
|---|---|
| `base/empty` | Nothing – only Robot.java + AdvantageKit logging |
| `test/shooter` | Only Shooter |
| `test/hood` | Only Hood |
| `test/indexer` | Only Indexer |
| `test/intake` | Only Intake |
| `test/intake-shoulder` | Only IntakeShoulder |
| `test/dashboard` | Only DashboardManager |
| `test/all-mechanisms` | The 5 mechanisms together (real motors), no swerve and no limelight |
| `test/all-sims` | **Simulation** of the 5 mechanisms (only the IOSim classes, even on the real robot – the motors won't move) |
| `test/limelight-only` | Only the limelights, **without** swerve |
| `test/swerve-with-limelight` | Swerve **with** the limelights, like the original |
| `test/swerve-only` | Only swerve, without limelights* |
| `test/swerve-sotm` | Swerve (without limelights) + SOTM* |

\* `Swerve.java` imports the limelight classes, so their files are in the branch, but they are created with an empty list and don't run.

Only swerve has buttons (driving + gyro reset with Option). The mechanisms run their default command only, like in the original.

## Recommended order
1. `base/empty` – if it overruns here too, the problem is in Robot.java / logging.
2. Each branch on its own; watch the Driver Station for `Loop time of 0.02s overrun` and the per-subsystem breakdown that the CommandScheduler prints. In AdvantageScope: `LoggedRobot/FullCycleMS`, `LoggedRobot/UserCodeMS`.
3. Compare `test/all-mechanisms` and `test/all-sims`: if only the real one overruns, the problem is in the communication with the motors (CAN).
4. If no single branch overruns but `main` does, it's the combination, or the buttons/commands that exist only in `main`.
