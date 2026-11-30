# FTC robot Java OpModes

Standalone Java OpModes for an FTC robot using a REV Control Hub, REV HD Hex shooter motors, goBILDA servos, and a goBILDA Pinpoint V2 with two 4-Bar odometry pods.

This is a **source-only** collection, not a complete Android Studio FTC SDK project. Copy the `.java` files you want into `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` in an FTC SDK project. Configure the hardware names used by each file in the Driver Station robot configuration.

## Current files

| File | Purpose |
| --- | --- |
| `ShooterManualHood.java` | Shooter RPM and manual hood adjustment. |
| `TurretOnlyControl.java` | Two position-mode turret servos with manual movement and automatic turns. |
| `PinpointRelativePose.java` | Read-only `(x, y, theta)` odometry display; X/Y are millimeters and theta is degrees. |
| `PinpointMecanumPoseHold.java` | Mecanum drive and automatic pose hold, with Pinpoint telemetry and a stop-on-divergence guard. **This hold controller is still being tested on the robot.** |
| `TurretFieldLock.java` | Turret field lock: the turret keeps a fixed field heading while the robot turns, with an optional point lock on a fixed field `(x, y)` target. Uses the Pinpoint pose and two position servos. |

## Earlier standalone variants

| File | Purpose |
| --- | --- |
| `ShooterHood3000.java` | Fixed 3000 RPM shooter controls and hood modes. |
| `TurretContinuousControl.java` | Alternative turret code for continuous-rotation servo mode. |
| `TwoMotorsTurretHood.java` | Earlier combined shooter, turret, and hood controls. |
| `TwoMotorsTurretHoodIntake.java` | Earlier combined version with an intake motor. |

Each class is an independent OpMode. Do not run multiple control OpModes at once; select the one that matches the robot's current hardware setup.

## Odometry setup

The Pinpoint files use the built-in FTC `GoBildaPinpointDriver`, the hardware configuration name `pinpoint`, and the goBILDA 4-Bar pod preset. They use X offset `-107.92732 mm` and Y offset `-34.73125 mm`. The Pinpoint V2 needs FTC SDK **11.1 or newer**. The pose origin is reset to `(0, 0, 0)` at START.

The mecanum file expects motors named `leftup`, `rightup`, `leftdown`, and `rightdown`. Its position-hold response to forward/backward movement has been reported to drive away from the saved pose on the physical robot. The latest code limits hold power and stops it when the error grows, but the underlying mismatch is not yet verified. Use `PinpointRelativePose.java` to check that X increases when the robot moves forward and Y increases when it moves left. Then check motor directions, the installed code revision shown in telemetry, and the forward error/command readout before relying on pose hold.

These files have not been compiled in this collection because the full FTC SDK project is not included.
