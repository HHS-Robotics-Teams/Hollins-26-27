# Pinnacle merge plan

Status: **merged and building on `27519-M2-BW` (2026-12-11), not yet installed or tested on Pinnacle.** Steps 2 to 5 are done.
Next: step 1, then step 6. "Pinnacle now" below means before the merge.

Goal: bring the shared code from Josh's latest branch, `15006-Josh-Testing`, into Pinnacle's branch, and give Pinnacle its own
`robots/pinnacle/` folder, without changing how Pinnacle drives, intakes or launches today.

| | Branch | Commit | Since they split (2026-09-02) |
| --- | --- | --- | --- |
| Into | `27519-M2-BW` (same code as `27519-M2`) | 5d66a1c | 9 commits, 15 files |
| From | `origin/15006-Josh-Testing` | 6c504f5 (12/11) | 87 commits, 106 files |

Josh's branch already contains everything in `15006-Josh-Testing-BW`, so this one merge brings in both. Checked
2026-12-11: it compiles as a practice build and as a meet build, and it gives the same three conflicts as `-BW` did.

## Rules for this merge

1. **Drive motors use one standard set of names** on every robot, because Road Runner's `MecanumDrive` looks them up.
2. **Odometry uses the standard name too:** `pinpoint`, the same as Nerdvana.
3. **Intake, spindexer and launcher keep Pinnacle's names.** They live only in `robots/pinnacle/`.
   Anything **added** to Pinnacle from now on uses the same name as Nerdvana (`turret`, `Webcam`, and so on).
4. **Every Pinnacle op mode has a unique name** starting with `Pinnacle`.
5. Every shared file that doesn't conflict comes in as Josh has it. The merge itself adds no Nerdvana or theCube changes.

## Decided (2026-12-11)

- Merge **Josh's latest**, not just `-BW`. Fetch again right before merging, in case Josh has pushed more.
- Shared hardware uses the **same names on every robot**: `frontleft`, `frontright`, `backleft`, `backright`,
  `pinpoint`, `imu`.
- Pinnacle is **getting a Pinpoint with odometry pods today**, so its profile uses `usePinpoint = true`.
- **Josh will confirm Pinnacle's hub config** later. The code work can be done before that; installing it cannot.
- **Pinnacle's hub faces logo RIGHT, USB BACKWARD.** In `Pinnacle.java`: `LogoFacingDirection.RIGHT`,
  `UsbFacingDirection.BACKWARD`.
- **No camera on Pinnacle for now.** Nothing in the merge may need one; aiming by AprilTag can be added later.
- **Launcher speeds start as they are now.** Pinnacle keeps its 1500 target and 200 idle. Josh's speeds stay as merged.
- **Pinnacle's turret is fixed for this meet.** Treat the launcher as facing one way (`PinnRoute` `launchArc = 0`), and
  don't look up a turret motor, so the code runs without one in the config.
- **When Pinnacle's turret does move**, its motor is named `turret` and is limited to 170 degrees each way. Measure its
  ticks per degree first. Nerdvana's turret gets the same limit (step 8).
- Pinnacle's team **pauses changes to `27519-M2`** until the merge is tested.
- **Hide other robots' op modes** on each Driver Station, as a separate change after the merge (step 8).
- After testing, the work goes back to `27519-M2` **by pull request**.

## Open questions

**For Josh: Pinnacle**

| # | Question |
| --- | --- |
| J1 | What are the device names and ports in Pinnacle's active config? (names table below) |
| J2 | Is the Pinpoint named `pinpoint`, and which I2C port is it on? Nerdvana's is on Control Hub I2C port 0 |

**For Josh: shared code.** None of these block Pinnacle.

| # | Question |
| --- | --- |
| J3 | OK to fix the three items under "Shared code fixes"? |
| J4 | OK to limit Nerdvana's turret to 170 degrees each way (step 8)? It can now go to 180 for `BACKWARD` and `TRACK_HIVE`, which is too far for the camera cable |
| J5 | `CompDriveV2` opens the camera with default settings. On 12/8 those saw no tag at about 65 in; full-size search at 800x600 did. Use `NerdTurretAligner.openCamera` there too? |
| J6 | For later tuning: the new speed table gives 1700 from 60 in and up. On 12/8, 1480 scored at about 65 in and 1560 at about 70 in (camera distance, before the launcher gains changed) |

**For Pinnacle's team**

| # | Question |
| --- | --- |
| P1 | Which pods are being fitted: goBILDA 4-bar (like Nerdvana) or swingarm? |
| P2 | Which way should `M1_Auto` move: with the intake leading or following? |
| P3 | Are the new op mode names below OK? |
| P4 | Which way does the fixed turret point: the same way as the intake, or opposite? (Needed for AUTO routes only) |

## What we found

### Names in the robot's config

Names are case-sensitive, so `leftfront` and `leftFront` are different devices.

| Device | Pinnacle now | After the merge | Nerdvana (for reference) |
| --- | --- | --- | --- |
| Front left drive | `leftfront` | **`frontleft`** | `frontleft` |
| Front right drive | `rightfront` | **`frontright`** | `frontright` |
| Back left drive | `leftrear` | **`backleft`** | `backleft` |
| Back right drive | `rightrear` | **`backright`** | `backright` |
| Intake motor | `intakefront` | keep | `intakeFront` |
| Spindexer motor | `spindexer` | keep | none (`conveyor`) |
| Launcher motor | `launcher` | keep | `launcher` |
| Counter roller (CR servo) | `counterroller` | keep | `counterRoller` |
| Turret motor (later) | none, fixed for this meet | **`turret`** when added | `turret` |
| Camera (later) | none | **`Webcam`** when added | `Webcam` |
| IMU | not used in code | `imu` (needed by Road Runner) | `imu` |
| Pinpoint (being added) | not in code yet | **`pinpoint`** | `pinpoint` |

These names come from the code. **Compare them with the actual config on Pinnacle's Control Hub before changing anything.**

The two pods plug into the Pinpoint, not the hub, so they have no config names of their own.

The four drive names must change in the code and in the hub config together. The config must also be named
`pinnacle` (or `pinnacle-something`), because `RobotProfiles` picks the robot from the config name.

### Motor directions

Pinnacle's code reverses the **right** side and feeds it negated sticks. That works out the same as the shared
convention, **left side reversed and positive = forward**, for driving, strafing and turning. So Pinnacle's profile
uses left reversed, like Nerdvana.

The catch: **any hard-coded drive power changes sign.** `M1_Auto` uses +0.75, which today drives in the opposite
direction to pushing the stick forward. It must become -0.75 to keep moving the same way.

### Odometry install, while the robot is apart

- [ ] Forward-facing pod goes to the Pinpoint's **X** port, sideways pod to **Y**.
- [ ] Write down the pod type, and how far each pod is from the robot's center.
- [ ] Add it to the config as a goBILDA Pinpoint named `pinpoint`. Use Control Hub I2C port 0 if possible, like Nerdvana.
- [ ] Push the robot by hand: both pods should roll freely and stay on the floor.

Starting value for `inPerTick`: 4-bar pods 0.00198, swingarm pods 0.00297. Both are then measured with `ForwardPushTest`.
`Pinnacle TeleOp` doesn't use the Pinpoint, so it works whether or not the Pinpoint is ready. `Drive [pinn]`,
Road Runner and the test AUTOs do need it.

### Conflicts

A trial merge (no files changed) gives three text conflicts:

| File | Resolution |
| --- | --- |
| `aProccedural/Components.java` | Both teams wrote their own. Pinnacle's moves to `robots/pinnacle/`; this path keeps Josh's |
| `aProccedural/Constants.java` | Pinnacle's is empty. Keep Josh's |
| `aProccedural/Example/ComponentsExample.java` | Example only. Keep Josh's |

And four problems git does not report:

1. **`Auto/` and `auto/` collide.** Pinnacle has `Auto/M1_Auto.java`; the shared code has `auto/`. Windows and Mac
   treat these as one folder, but Java treats them as two packages. Move `M1_Auto` out *before* merging.
2. **New robots inherit Nerdvana's tuning.** The defaults in `MecanumDrive.Params` are Nerdvana's measured values.
   `Pinnacle.java` must set every value itself, with the path gains at 0 until tuned.
3. **Nerdvana's op modes will show on Pinnacle's Driver Station** (`CompDriveV1` and others). Most will stop with a
   missing-device error on Pinnacle. Two names differ only by a capital letter: `Intake_Test` (Pinnacle) and
   `Intake_test` (Nerdvana).
4. **SDK 11 becomes SDK 12**, with newer Gradle, Road Runner and Dashboard. Pinnacle's Driver Station app must be
   updated to 12.0 as well. Pinnacle's programmers need Android Studio's JDK 25 (see `CLAUDE.md`).

## New layout for Pinnacle

Folder name is lowercase to match `robots/nerdvana/` and `robots/thecube/`. Tag: `pinn`.

| New file in `robots/pinnacle/` | What it holds |
| --- | --- |
| `Pinnacle.java` | Config name, drive directions, hub orientation, odometry, tuning |
| `PinnComponents.java` | Pinnacle's current `Components.java`: its own intake, spindexer, launcher and counter roller names |
| `PinnMechanisms.java` | Launch and intake actions for Road Runner AUTOs. Pauses only, at first |
| `PinnRoute.java` | Robot size and intake/launcher sides for routes and MeepMeep |
| `PinnAutos.java` | Approved AUTO list, empty at first |

Then add `Pinnacle.ROBOT` to `RobotProfiles.ROBOTS`. That also gives Pinnacle a basic `Drive [pinn]` TeleOp and the
shared test AUTOs.

Op modes move to `robots/pinnacle/opmodes/`, in the Driver Station group `Pinnacle`:

| Now | New class | New Driver Station name |
| --- | --- | --- |
| `M1_Telop` | `PinnTeleOp` | `Pinnacle TeleOp` |
| `Drivetrain_Test` | `PinnDriveTest` | `Pinnacle Drive Test` |
| `Intake_Test` | `PinnIntakeTest` | `Pinnacle Intake Test` |
| `Spindexer_Test` | `PinnSpindexerTest` | `Pinnacle Spindexer Test` |
| `M1_Auto` (AUTO) | `PinnMoveAuto` | `Pinnacle Move Auto` |
| `DO NOT USE - DT` | none | Remove: same code as `Drivetrain_Test` |

`LeoConstants`, `LeoShenanigans/` and `AutoTest` are not used by any op mode. Leave them where they are.

## Steps

### 1. At the robot (before step 6; steps 2 to 5 do not have to wait for it)
- [ ] Josh confirms the active config against the names table (J1 and J2).
- [ ] Finish the odometry install list above.
- [ ] Record today's behavior: drive, strafe, turn, intake, launch, and which way `M1_Auto` moves.

### 2. Prepare Pinnacle's branch (one commit, before the merge)
- [x] Move `Components.java` and the op modes to `robots/pinnacle/`, with the new class and Driver Station names.
- [x] Remove the old `Auto/` folder completely.
- [x] Put `Constants.java` and `ComponentsExample.java` back to the version both branches started from.

Result: the merge had no conflicts, and Pinnacle's moves are a separate commit.

### 3. Merge
- [x] Fetch, then merge `origin/15006-Josh-Testing` into `27519-M2-BW`.
- [x] Check that no folder names differ only by capital letters.

### 4. Add the Pinnacle profile
- [x] Create the profile files above and register the robot. Hub logo RIGHT, USB BACKWARD.
- [x] Change the four drive names in `PinnComponents`, reverse the left side, and flip the sign of drive powers in
      the TeleOp, the drive test and the AUTO.
- [x] Correct the device names in `CLAUDE.md` and add Pinnacle to its robot table.

### 5. Build checks (on the PC)
- [x] Practice build and meet build (`-PmeetBuild`) both compile, and MeepMeep compiles.
- [x] No two op modes share a name, even ignoring capitals.
- [x] Files used by Nerdvana and theCube are unchanged from `15006-Josh-Testing`, except the
      new line in `RobotProfiles.java` (none of the shared fixes are in yet).

### 6. On Pinnacle, wheels off the floor first
- [ ] Keep a copy of the old config, so the old code can still run if we need to go back.
- [ ] Make the new config named `pinnacle`, with the four new drive names. Update the Driver Station app to 12.0.
- [ ] `Pinnacle Drive Test`: each wheel turns the right way, then drive, strafe and turn on the floor.
- [ ] `Pinnacle Intake Test`, `Pinnacle Spindexer Test`, then `Pinnacle TeleOp`: same as step 1.
- [ ] `Pinnacle Move Auto` (clear space behind the robot: it drives backward for 0.5 s at 75% power): moves the same way as step 1.
- [ ] `Drive [pinn]`: drives correctly, and x, y and heading change the right way when the robot is pushed
      forward, pushed left and turned left (all should go up).

### 7. Road Runner tuning (separate job, after the merge works)
Until `kS` and `kV` are measured they are 0, so the shared test AUTOs run on Pinnacle but the robot doesn't move.

- [ ] `DeadWheelDirectionDebugger`, `ForwardPushTest`, then the rest in the order given in the Robot Configs doc; record
      results in `Pinnacle.java`.

### 8. Follow-up changes (separate commits, agreed with Josh)
- [ ] Nerdvana turret: set `turret_Max_Left_Pos` / `turret_Max_Right_Pos` to -1309 / 1309 (170 degrees at 7.7 ticks per
      degree; now -1300 / 1400). `BACKWARD` then stops at 170 instead of 180.
- [ ] Show each robot only its own op modes, using the active config name, as `TeleOpModes` already does.
- [ ] Open the pull request into `27519-M2`.

## Shared code fixes to agree with Josh

These are already in `15006-Josh-Testing`. They affect any robot, not just Pinnacle.

1. **theCube's names are out of date.** `MecanumDrive` now asks for `frontleft` etc., but theCube's hub config had
   `leftFront` etc. when last read (2026-11-20). theCube's config needs the same four renames. `CLAUDE.md` also
   still lists the old names.
2. **Drive-encoder distance is wrong.** `MecanumDrive.DriveLocalizer` no longer multiplies by `inPerTick`, so robots
   without a Pinpoint (theCube) report ticks as inches. Nerdvana and Pinnacle use a Pinpoint, so they aren't affected.
3. **Right-side reverse flags do nothing.** The two lines that apply them to the motors are commented out, and there are
   two sets of flag names. Pinnacle isn't affected with the left side reversed.

Also: Josh's changes since 12/8 alter the turret power, presets and servo positions that `CompDriveV2UNO` shares.
Retest it on Nerdvana before relying on it.

## Existing Pinnacle issues (not part of the merge)

Found while reading the code. Keep the current behavior during the merge, then offer these to Pinnacle's team.

- `M1_Telop`: letting go of X during spin-up is missed, so the robot launches anyway and keeps launching until X is
  pressed and released again.
- `M1_Telop`: the counter roller is never turned on. Only the spindexer test runs it.
- `Spindexer_Test`: reads the spindexer motor before `init()` sets it up, so it can crash if it's the first op mode run.
- `Spindexer_Test`: X freezes the whole op mode for 1.5 s while the launcher spins up.
