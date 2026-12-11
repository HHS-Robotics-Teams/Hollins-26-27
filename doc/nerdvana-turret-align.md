# Nerdvana turret auto-align (camera on the HIVE tag)

Branch: `15006-Josh-Testing-BW` · Date: 2026-12-04 · Status: **code compiles, not yet tested on the robot**

## Goal
Add a webcam to nerdvana (15006) and use it to aim the **turret** at the HIVE AprilTag cluster.
For testing, a gamepad button that nerdvana does not use runs the align code while held.
The align code is its own class, so it can later go into the match TeleOp.

## Decisions
| Question | Decision |
| --- | --- |
| Camera | USB webcam on the Control Hub, **mounted on the turret** (turns with it) |
| Button | **Hold Y** = align. Release stops. A D-pad preset cancels until Y is pressed again |
| Test op mode | Copy of `CompDriveV1` (all match controls) **plus** align |
| Target | Own alliance's **SCORING** cluster, chosen during INIT (X = BLUE, B = RED) |

Why the camera goes on the turret: the tag's bearing *is* the aim error, so the turret simply turns until
the bearing is 0. Camera calibration errors only change how fast it gets there, not where it stops.

## Research notes
- **theCube's no-turret test** (`unoq/NoTurretTestOp.java`, from branch `BW-Cube-Testing-Drive`): theCube has
  no turret, so it aims by turning the whole chassis to a heading sent by the UNO Q. Hold LT to aim; the
  turn stick always wins; old commands (> 300 ms) are ignored; gains are live-tunable in Dashboard.
  The nerdvana aligner follows the same pattern, but uses a webcam and moves the turret.
- **Buttons nerdvana already uses** (`CompDriveV1`): both sticks, all 4 D-pad directions, LB, RB, B, LT, RT.
  Free: A, X, **Y**, Back, Start, stick buttons.
- **Turret encoder** (`Constants`, `TurretStateMachine`): Right preset +690 (90 deg), Left -710 (90 deg),
  Backwards -1375 (180 deg) => about **7.7 ticks per degree**; positive ticks turn the turret right.
  Safety limits -1940 to +690 are enforced by `TurretStateMachine`.
- **AprilTags (SDK 12)**: BIOBUZZ tags are 4-tag clusters named "RED SCORING", "RED AUDIENCE",
  "BLUE AUDIENCE", "BLUE SCORING". They move with the HIVE when it tips: good for aiming, not for
  locating the robot on the field.

## Work done

### 1. Merged `BW-Cube-Testing-Drive` into this branch
- No file was changed on both branches, so nothing conflicted and no nerdvana code changed.
- Brought in: `unoq/` package (UNO Q link, `NoTurretTestOp`, `UnoTestTeleOp`), `teleop/DriveOpMode` +
  `TeleOpModes` ("Drive [nerd]" on the Driver Station), `CLAUDE.md`, `tools/meet-build.sh`,
  the `-PmeetBuild` switch in `TeamCode/build.gradle` (leaves `unoq/` out of meet builds), and a default
  `launch(aim, distance)` method in `Mechanisms` (no change needed in `NerdMechanisms`).

### 2. JDK aligned on **JDK 25** (Android Studio's bundled JBR)
- The old `jbr-21` path no longer exists. `CLAUDE.md` now documents JDK 25.
- `tools/meet-build.sh` no longer hard-codes a path: it uses `JAVA_HOME` if set, otherwise finds Android
  Studio's `jbr` folder (`Android Studio2` or `Android Studio` on Windows, plus Mac/Linux locations).
- **Recommended:** commit `gradle/gradle-daemon-jvm.properties` (`toolchainVersion=25`) so Gradle uses
  JDK 25 on every laptop, downloading it if needed.
- Command-line build (PowerShell; change the folder to match your laptop):
  `$env:JAVA_HOME='C:/Program Files/Android/Android Studio2/jbr'; .\gradlew.bat assembleDebug`
- Build output goes to `~/.ftc_builds/Hollins-26-27`, not `TeamCode/build`.

### 3. New code
**`TeamCode/.../robots/nerdvana/NerdTurretAligner.java`** — the reusable align class
- Finds the alliance's `"<COLOR> SCORING"` tags (whole cluster preferred over a single tag).
- On each new camera frame: `new target = current ticks + DIRECTION x (bearing + AIM_OFFSET_DEG) x TICKS_PER_DEG x GAIN`.
- Sets the target through `TurretStateMachine` (`CUSTOM_TARGET`), so the turret limits still apply.
- Tag lost: the turret holds where it is. It never searches by itself.
- Status shown on the Driver Station:

  | Status | Meaning |
  | --- | --- |
  | OFF | Y not held |
  | SEARCHING | Y held, tag never seen |
  | NO_TAG | tag lost for more than `LOST_MS` |
  | ALIGNING | turret moving toward the tag |
  | ON_TARGET | within `TOLERANCE_DEG` |
  | AT_LIMIT | the tag is outside the turret's travel limits |

- Live-tunable in FTC Dashboard under **NerdTurretAligner**:

  | Setting | Start | What it does |
  | --- | --- | --- |
  | `CAMERA_NAME` | `Webcam` | Webcam name in the robot config |
  | `TICKS_PER_DEG` | 7.7 | Turret ticks per degree |
  | `GAIN` | 0.8 | Share of the error fixed per frame (below 1 avoids overshoot from camera lag) |
  | `TOLERANCE_DEG` | 1.0 | Close enough: stop correcting |
  | `AIM_OFFSET_DEG` | 0 | Aim the launcher, not the camera (set from test shots) |
  | `DIRECTION` | -1 | Flip to +1 if the turret turns away from the tag |
  | `LOST_MS` | 300 | How long without the tag before it counts as lost |

**`TeamCode/.../OpModes/Telop/NerdTurretAlignTest.java`** — TeleOp **"Nerd Turret Align Test"** (group Testing)

| Control | Action |
| --- | --- |
| INIT: X / B | Choose BLUE / RED (default RED) |
| **Y (hold)** | **Align turret to the SCORING tag** |
| D-pad | Turret presets (cancels align until Y is pressed again) |
| Everything else | Same as `CompDriveV1` |

## Robot setup: the turret camera

### Mounting
- **Point it the same way as the launcher**, lens level left-to-right. Any small sideways mismatch is
  fixed later with `AIM_OFFSET_DEG`.
- **Tilt it up** so the SCORING tags (on the bottom of the HIVE CELL) stay in view from your launch spots.
  Check this with the camera stream (below) from the near and far launch positions.
- **Mount it upright (landscape, cable to the side or bottom as designed).** If it ends up upside down,
  left and right swap, which flips the bearing sign: fix with `DIRECTION` (+1 instead of -1).
- Mount it as close to the turret's rotation axis as practical, and rigidly: any wobble shows up as aim jitter.
- **Cable:** the turret travels from -1940 to +690 ticks, about **-250 deg to +90 deg (~340 deg total)**.
  Leave enough slack and strain relief that the USB cable is never pulled or pinched across that whole range.
  Run the turret through Left, Backwards and the far limit by hand-command before trusting it.

### How the Control Hub finds (enumerates) the camera
1. Plug the webcam into the Control Hub's **USB 2.0 port** (the USB 3.0 port can interfere with the
   2.4 GHz Wi-Fi). Use a powered/quality cable; a loose USB connection shows up as the camera dropping out.
2. On the Driver Station: **Configure Robot > Edit** the nerdvana config **> Scan**. The camera appears as
   **"Webcam 1"** with its **serial number**.
3. **Rename it to exactly `Webcam`** (capital W; the code looks for that name), **Save**, and restart the robot.
4. The config remembers the camera **by its serial number**. If you swap in a different camera (even the same
   model), **Scan again** and rename it. Some cheap webcams have no serial number; those can be lost
   when moved to another USB port, so rescan if the camera "disappears".
5. Seeing the image: while an op mode is in **INIT**, use the Driver Station menu **(three dots) > Camera Stream**
   and tap the picture to refresh. (Not available while the op mode is running.)

### How the code uses it
```
NerdTurretAlignTest.init()
  -> new AprilTagHelper(hardwareMap, NerdTurretAligner.CAMERA_NAME)      // CAMERA_NAME = "Webcam"
       -> hardwareMap.get(WebcamName.class, "Webcam")                    // must match the config name
       -> VisionPortal + AprilTagProcessor (SDK 12 game tag library = BIOBUZZ clusters)
  camera starts streaming during INIT; INIT telemetry shows "Camera: STREAMING"

loop() -> aligner.update(Y held)
  -> camera.getDetections()                         // latest frame's tags
  -> keep only "<ALLIANCE> SCORING" (cluster preferred)
  -> ftcPose.bearing (deg, + = tag left of camera), ftcPose.range (in)
  -> if Y held: new turret target = current + DIRECTION x (bearing + AIM_OFFSET_DEG) x TICKS_PER_DEG x GAIN

stop() -> camera.stop()                             // closes the VisionPortal
```

### Camera troubleshooting
| Symptom | Likely cause / fix |
| --- | --- |
| INIT error "Unable to find a hardware device with the name **Webcam**" | Config name is not exactly `Webcam`, the config was not saved / activated, or the camera was not scanned. Or change `CAMERA_NAME` in Dashboard to match. |
| Camera state not STREAMING | USB loose or on a bad port/cable; unplug, replug, restart the robot. |
| Tag visible in Camera Stream but telemetry says "not visible" | Wrong alliance chosen in INIT (it only accepts `<ALLIANCE> SCORING`), or the tag is too small/blurred: get closer, add light, lower exposure. |
| Bearing sign wrong (tag on left shows negative) | Camera mounted upside down: set `DIRECTION` = +1. |
| Range looks wrong | Webcam model not in the SDK's built-in lens calibration list, so it uses a default estimate (the log warns about this). Aiming still works because the turret drives bearing to 0; only range is off. Known-calibrated models include the Logitech C270 and C920. |
| Turret jitters around the tag | Lower `GAIN`, raise `TOLERANCE_DEG`, check the camera mount is rigid. |

### Optional camera settings (later)
640x480 (the default) is fine. If the image blurs while the turret turns, set manual exposure (~6 ms) and
raise gain in `AprilTagHelper`; ask before changing it, since other op modes share that helper.

## Test procedure
1. **Bench, Y not held:** confirm the tag is found and the bearing is **positive when the tag is left** of the camera.
2. In Dashboard set `GAIN` = 0.3, then hold Y. The turret should turn **toward** the tag.
   If it turns away, set `DIRECTION` = +1.
3. Raise `GAIN` until it settles quickly without overshooting; adjust `TOLERANCE_DEG` if it hunts.
4. Take test shots and set `AIM_OFFSET_DEG` so the launcher (not the camera) is on target.
5. Record the final values in `NerdTurretAligner.java`, and copy `TICKS_PER_DEG` into
   `NerdMechanisms.TURRET_TICKS_PER_DEGREE` so AUTO aiming uses it too.

Record results here:

| Setting | Final value | Notes |
| --- | --- | --- |
| `DIRECTION` | | |
| `TICKS_PER_DEG` | | |
| `GAIN` | | |
| `TOLERANCE_DEG` | | |
| `AIM_OFFSET_DEG` | | |

## Open items
- Commit and push: merge, JDK edits, `gradle-daemon-jvm.properties`, the two new files, and this doc.
- `NerdMechanisms` (AUTO) still describes older hardware (leftRoller/rightRoller/kicker, launcher reversed)
  than `Components`/`CompDriveV1` (conveyor/counterRoller, launcher forward). The align test uses
  `Components`, so it is not affected; AUTO is.
- After testing: add hold-Y align to `CompDriveV1` (about 5 lines).
- Android Studio may show false "cannot resolve" errors until **File > Sync Project with Gradle Files**.
