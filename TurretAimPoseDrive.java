package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Robot-centric mecanum driving, Pinpoint position hold, and target aiming.
 *
 * Left stick: forward/backward and left/right movement.
 * Right stick X: clockwise/counterclockwise rotation.
 * While translating without a turn command, Pinpoint holds the heading so
 * small wheel differences do not make a sideways drive arc around.
 * With both sticks centered, the robot drives back toward its saved pose.
 * The turret automatically points the shooter toward TARGET_X_MM/TARGET_Y_MM.
 * All coordinates are relative to the robot's position at START.
 */
@TeleOp(name = "Turret Aim + Pose Drive", group = "TeleOp")
public class TurretAimPoseDrive extends LinearOpMode {

    // Names must exactly match the Robot Configuration on the Driver Station.
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String LEFT_UP_NAME = "leftup";       // front left
    private static final String RIGHT_UP_NAME = "rightup";     // front right
    private static final String LEFT_DOWN_NAME = "leftdown";   // rear left
    private static final String RIGHT_DOWN_NAME = "rightdown"; // rear right
    private static final String TURRET_1_NAME = "turret1";
    private static final String TURRET_2_NAME = "turret2";

    // The offsets you measured, in millimeters. Java uses a period, not a
    // comma, as the decimal separator.
    // X pod: sideways distance from robot center; left +, right -.
    // Y pod: forward/back distance from robot center; front +, rear -.
    private static final double X_POD_OFFSET_MM = -107.92732;
    private static final double Y_POD_OFFSET_MM = -34.73125;

    // If pushing the robot forward makes X decrease, set REVERSE_X to true.
    // If pushing the robot left makes Y decrease, set REVERSE_Y to true.
    private static final boolean REVERSE_X_ENCODER = false;
    private static final boolean REVERSE_Y_ENCODER = false;

    // Aiming point in MILLIMETERS from the START pose (0, 0, 0).
    // +X is straight ahead at START; +Y is to the robot's left at START.
    // (1000, 0) is an example: a point 1 meter straight ahead of the start.
    // Change both numbers to the coordinates of your real shooting target.
    private static final double TARGET_X_MM = 1000.0;
    private static final double TARGET_Y_MM = 0.0;

    // Where the turret's vertical rotation axis is relative to robot center.
    // These default to zero; measure them if the turret is off-center.
    // +forward points toward the robot's front, +left to the robot's left.
    private static final double TURRET_PIVOT_FORWARD_MM = 0.0;
    private static final double TURRET_PIVOT_LEFT_MM = 0.0;

    // When both servos are at HOME_POSITION, which way does the barrel point
    // relative to robot forward? Zero means straight forward; +90 means left.
    // Mechanically align that home position, or change this angle to match.
    private static final double TURRET_HOME_BARREL_ANGLE_DEG = 0.0;

    // Two goBILDA 5-turn servos, each in POSITION/SERVO mode, share the turret.
    // Their full 500-2500 us signal range corresponds to about 1800 degrees.
    // Servo gear : turret gear = 1 : 1.5, so 1 turret degree needs 1.5 servo
    // degrees. The +/-400 turret limit leaves room within the servo travel.
    private static final double SERVO_TRAVEL_DEG = 1800.0;
    private static final double SERVO_DEG_PER_TURRET_DEG = 1.5;
    private static final double HOME_POSITION = 0.50;
    private static final double MAX_TURRET_DEG = 400.0;
    private static final double FULL_TURN_DEG = 360.0;
    private static final double AIM_UPDATE_THRESHOLD_DEG = 0.2;
    private static final double MIN_TARGET_DISTANCE_MM = 20.0;

    // If the second servo is mirrored, it may need the opposite direction.
    // Check with the servo gears disengaged so the two servos do not fight.
    private static final boolean SERVO_2_REVERSED = false;

    // Switch this to true to drive as if the opposite end were the front.
    // It reverses left-stick translation. Right-stick rotation keeps the
    // same clockwise/counterclockwise direction.
    private static final boolean REVERSE_FRONT = false;

    // These are the usual motor directions for a direct-drive mecanum robot.
    // If pushing the left stick forward does not make ALL FOUR wheels drive
    // the robot forward, change the direction of the incorrect motor(s).
    // These settings are separate from REVERSE_FRONT above.
    private static final boolean REVERSE_LEFT_UP_MOTOR = true;
    private static final boolean REVERSE_RIGHT_UP_MOTOR = false;
    private static final boolean REVERSE_LEFT_DOWN_MOTOR = true;
    private static final boolean REVERSE_RIGHT_DOWN_MOTOR = false;

    // Stick movements smaller than this are treated as zero. This prevents
    // tiny controller noise from repeatedly changing the saved hold pose.
    private static final double STICK_DEADBAND = 0.06;

    // During manual translation, use Pinpoint heading to resist unintended
    // rotation. The right stick always overrides this correction. Increase
    // KP a little if the robot still arcs; lower it if the robot wiggles.
    // Keep the correction capped so it cannot overpower the driver's strafe.
    private static final double STRAIGHT_HEADING_KP = 0.018; // power per degree
    private static final double STRAIGHT_HEADING_MAX_POWER = 0.25;
    private static final double STRAIGHT_HEADING_TOLERANCE_DEG = 0.75;

    // Position control: P pulls toward the saved spot, while D opposes
    // ongoing motion. D helps the robot brake after you release the stick
    // instead of sailing past the target and oscillating.
    // These are STARTING values; tune them on your robot.
    private static final double HOLD_TRANSLATION_KP = 0.002;  // power per mm
    private static final double HOLD_TRANSLATION_KD = 0.0006; // power per (mm/s)
    private static final double HOLD_HEADING_KP = 0.012;     // power per degree
    private static final double HOLD_MAX_POWER = 0.20;      // motor power limit
    private static final double HOLD_POSITION_TOLERANCE_MM = 8.0;
    private static final double HOLD_VELOCITY_TOLERANCE_MM_PER_SEC = 20.0;
    private static final double HOLD_HEADING_TOLERANCE_DEG = 2.0;

    // Safety check: while pose hold is trying to drive back, the distance to
    // the saved point should shrink. Remember the SMALLEST error seen since
    // hold began; if the error grows enough from that value, stop driving.
    // This also catches slow divergence over several check intervals.
    private static final double HOLD_CHECK_INTERVAL_SEC = 0.20;
    private static final double HOLD_MAX_ERROR_GROWTH_MM = 15.0;
    private static final double HOLD_CHECK_MIN_ERROR_MM = 20.0;
    // Keep true for automatic pose hold. Set false while diagnosing drive
    // direction or Pinpoint measurements; manual driving still works.
    private static final boolean ENABLE_POSE_HOLD = true;

    private DcMotor leftUp;
    private DcMotor rightUp;
    private DcMotor leftDown;
    private DcMotor rightDown;
    private ServoImplEx turret1;
    private ServoImplEx turret2;

    // Servo position is a command, not a measured turret angle. Position
    // servos have internal feedback, but the FTC hub cannot read it here.
    private double commandedTurretDeg = 0.0;
    private double desiredTurretDeg = 0.0;
    private double targetBearingDeg = 0.0;
    private double targetDistanceMm = 0.0;
    private double pivotXmm = 0.0;
    private double pivotYmm = 0.0;
    private double commandedLookXmm = TARGET_X_MM;
    private double commandedLookYmm = TARGET_Y_MM;
    private String aimStatus = "WAITING FOR PINPOINT";

    @Override
    public void runOpMode() {
        // Connect the Java variables to the configured hardware.
        leftUp = hardwareMap.get(DcMotor.class, LEFT_UP_NAME);
        rightUp = hardwareMap.get(DcMotor.class, RIGHT_UP_NAME);
        leftDown = hardwareMap.get(DcMotor.class, LEFT_DOWN_NAME);
        rightDown = hardwareMap.get(DcMotor.class, RIGHT_DOWN_NAME);
        turret1 = hardwareMap.get(ServoImplEx.class, TURRET_1_NAME);
        turret2 = hardwareMap.get(ServoImplEx.class, TURRET_2_NAME);
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        configureMotor(leftUp, REVERSE_LEFT_UP_MOTOR);
        configureMotor(rightUp, REVERSE_RIGHT_UP_MOTOR);
        configureMotor(leftDown, REVERSE_LEFT_DOWN_MOTOR);
        configureMotor(rightDown, REVERSE_RIGHT_DOWN_MOTOR);

        // Set the full 5-turn PWM range and send both turret servos to home.
        // INIT may move the turret. The robot's START heading is calibrated
        // only later, after the turret has had time to reach its home.
        PwmControl.PwmRange fullRange = new PwmControl.PwmRange(500, 2500);
        turret1.setPwmRange(fullRange);
        turret2.setPwmRange(fullRange);
        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(SERVO_2_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        commandTurret(0.0);

        // Both pods are goBILDA 4-Bar pods. The driver knows their encoder
        // resolution. The offsets tell it where their WHEEL CENTERS are.
        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        GoBildaPinpointDriver.EncoderDirection xDirection = REVERSE_X_ENCODER
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
        GoBildaPinpointDriver.EncoderDirection yDirection = REVERSE_Y_ENCODER
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
        pinpoint.setEncoderDirections(xDirection, yDirection);

        telemetry.addLine("Keep robot still when pressing START.");
        telemetry.addLine("The START position becomes (0, 0, 0).");
        telemetry.addData("Look target (x, y)", "(%.1f mm, %.1f mm)",
                TARGET_X_MM, TARGET_Y_MM);
        telemetry.addLine("Turret goes to home at INIT; keep robot still at START.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Reset the location to (0, 0, 0) and calibrate the Pinpoint IMU.
        // Do this only once while stationary. The calibration takes a short
        // time, so wait before reading pose or allowing pose hold to run.
        pinpoint.resetPosAndIMU();
        sleep(300);

        // Saved pose to hold when the joysticks are centered. Starting at
        // zero means a push immediately after START sends us back to start.
        double holdXmm = 0.0;
        double holdYmm = 0.0;
        double holdHeadingDeg = 0.0;

        // Heading to maintain while moving the left stick without turning.
        // After an intentional right-stick turn, the new heading becomes the
        // target. This is separate from the saved pose used after release.
        double driveHeadingTargetDeg = 0.0;
        boolean headingTargetValid = false;
        boolean wasTurning = false;

        // The fault stays latched until the driver moves a stick again. This
        // prevents a misconfigured pose loop from repeatedly driving away.
        boolean holdFault = false;
        boolean checkingHoldProgress = false;
        double errorAtCheckStartMm = 0.0;
        ElapsedTime holdCheckTimer = new ElapsedTime();

        try {
            while (opModeIsActive()) {
                // Every read must follow update() or it may show old values.
                pinpoint.update();
                GoBildaPinpointDriver.DeviceStatus status =
                        pinpoint.getDeviceStatus();
                boolean poseReady = status == GoBildaPinpointDriver.DeviceStatus.READY;

                // getPosition() returns a Pose2D. We explicitly ask for mm
                // and degrees so the Driver Station display is unambiguous.
                Pose2D pose = pinpoint.getPosition();
                double xMm = pose.getX(DistanceUnit.MM);
                double yMm = pose.getY(DistanceUnit.MM);
                double headingDeg = pose.getHeading(AngleUnit.DEGREES);
                poseReady = poseReady && Double.isFinite(xMm)
                        && Double.isFinite(yMm)
                        && Double.isFinite(headingDeg);
                if (!poseReady) {
                    // Reacquire the current heading when Pinpoint becomes
                    // ready again instead of steering toward a stale angle.
                    headingTargetValid = false;
                }

                // FTC reports negative left-stick Y when pushed forward.
                // Positive values here mean forward, right, and clockwise.
                double forward = deadband(-gamepad1.left_stick_y);
                double right = deadband(gamepad1.left_stick_x);
                double clockwise = deadband(gamepad1.right_stick_x);

                // Reversing the driver-facing front only changes manual
                // translation. Odometry and automatic pose hold still use
                // the robot's physical X/Y axes.
                if (REVERSE_FRONT) {
                    forward = -forward;
                    right = -right;
                }

                boolean justReleasedTurn = wasTurning && clockwise == 0.0;
                if (poseReady && (!headingTargetValid || clockwise != 0.0
                        || justReleasedTurn)) {
                    // Follow the driver's intentional turn. Capture the
                    // final heading again on the first loop after release.
                    driveHeadingTargetDeg = headingDeg;
                    headingTargetValid = true;
                }
                wasTurning = clockwise != 0.0;

                double straightHeadingErrorDeg = 0.0;
                double straightTurnCorrection = 0.0;
                if (poseReady && headingTargetValid && clockwise == 0.0
                        && (forward != 0.0 || right != 0.0)) {
                    straightHeadingErrorDeg = wrapDegrees(
                            driveHeadingTargetDeg - headingDeg);
                    if (Math.abs(straightHeadingErrorDeg)
                            > STRAIGHT_HEADING_TOLERANCE_DEG) {
                        // Pinpoint heading is positive counterclockwise;
                        // mecanum turn input is positive clockwise.
                        straightTurnCorrection = clamp(
                                -STRAIGHT_HEADING_KP * straightHeadingErrorDeg,
                                -STRAIGHT_HEADING_MAX_POWER,
                                STRAIGHT_HEADING_MAX_POWER);
                    }
                }

                if (justReleasedTurn && poseReady) {
                    // Avoid jumping back to the pose from one loop before
                    // the driver released the rotation stick.
                    holdXmm = xMm;
                    holdYmm = yMm;
                    holdHeadingDeg = headingDeg;
                }

                boolean driverMoving = forward != 0.0 || right != 0.0
                        || clockwise != 0.0;
                String mode;
                double debugForwardErrorMm = 0.0;
                double debugForwardCommand = 0.0;
                double debugForwardVelocityMmPerSec = 0.0;
                double debugDistanceToHoldMm = 0.0;

                if (driverMoving) {
                    // The driver's commands always take priority. While the
                    // driver moves, keep updating the pose we will hold after
                    // the sticks return to center.
                    holdFault = false;
                    checkingHoldProgress = false;
                    if (poseReady) {
                        holdXmm = xMm;
                        holdYmm = yMm;
                        // Preserve the straight-drive heading even if the
                        // wheels made us drift slightly while translating.
                        holdHeadingDeg = clockwise != 0.0
                                ? headingDeg : driveHeadingTargetDeg;
                    }
                    setMecanumPower(forward, right,
                            clockwise + straightTurnCorrection, 1.0);
                    mode = straightTurnCorrection != 0.0
                            ? "MANUAL + HEADING CORRECTION" : "MANUAL";
                } else if (poseReady && !ENABLE_POSE_HOLD) {
                    setMecanumPower(0.0, 0.0, 0.0, 1.0);
                    mode = "POSE HOLD DISABLED";
                } else if (poseReady) {
                    // Error is measured in the STARTING coordinate frame.
                    // A positive X error means the saved spot is forward of
                    // our current spot in that starting frame; positive Y is
                    // to the left in that starting frame.
                    double errorXmm = holdXmm - xMm;
                    double errorYmm = holdYmm - yMm;
                    double errorHeadingDeg = wrapDegrees(
                            holdHeadingDeg - headingDeg);
                    double distanceToHoldMm = Math.hypot(errorXmm, errorYmm);
                    debugDistanceToHoldMm = distanceToHoldMm;

                    // Rotate the X/Y error into the robot's CURRENT frame.
                    // This is why hold works even after the robot turns.
                    double headingRad = Math.toRadians(headingDeg);
                    double errorForwardMm = Math.cos(headingRad) * errorXmm
                            + Math.sin(headingRad) * errorYmm;
                    double errorLeftMm = -Math.sin(headingRad) * errorXmm
                            + Math.cos(headingRad) * errorYmm;
                    debugForwardErrorMm = errorForwardMm;

                    // The Pinpoint also estimates movement speed. Convert
                    // that velocity into the robot's current axes so we can
                    // command braking opposite to its motion.
                    double velocityXmmPerSec = pinpoint.getVelX(DistanceUnit.MM);
                    double velocityYmmPerSec = pinpoint.getVelY(DistanceUnit.MM);
                    double velocityForwardMmPerSec =
                            Math.cos(headingRad) * velocityXmmPerSec
                            + Math.sin(headingRad) * velocityYmmPerSec;
                    double velocityLeftMmPerSec =
                            -Math.sin(headingRad) * velocityXmmPerSec
                            + Math.cos(headingRad) * velocityYmmPerSec;
                    debugForwardVelocityMmPerSec = velocityForwardMmPerSec;

                    // Ignore tiny errors so the motors do not hunt forever.
                    // The Y error is positive LEFT, while mecanum mixing below
                    // expects positive RIGHT, hence the minus sign.
                    double holdForward = Math.abs(errorForwardMm)
                            <= HOLD_POSITION_TOLERANCE_MM
                            && Math.abs(velocityForwardMmPerSec)
                            <= HOLD_VELOCITY_TOLERANCE_MM_PER_SEC ? 0.0
                            : HOLD_TRANSLATION_KP * errorForwardMm
                            - HOLD_TRANSLATION_KD * velocityForwardMmPerSec;
                    double holdRight = Math.abs(errorLeftMm)
                            <= HOLD_POSITION_TOLERANCE_MM
                            && Math.abs(velocityLeftMmPerSec)
                            <= HOLD_VELOCITY_TOLERANCE_MM_PER_SEC ? 0.0
                            : -HOLD_TRANSLATION_KP * errorLeftMm
                            + HOLD_TRANSLATION_KD * velocityLeftMmPerSec;
                    double holdClockwise = Math.abs(errorHeadingDeg)
                            <= HOLD_HEADING_TOLERANCE_DEG ? 0.0
                            : -HOLD_HEADING_KP * errorHeadingDeg;
                    debugForwardCommand = holdForward;

                    // Check progress only when there is a meaningful position
                    // error. A little drift near the target is normal.
                    if (!holdFault && distanceToHoldMm > HOLD_CHECK_MIN_ERROR_MM) {
                        if (!checkingHoldProgress) {
                            errorAtCheckStartMm = distanceToHoldMm;
                            holdCheckTimer.reset();
                            checkingHoldProgress = true;
                        } else if (holdCheckTimer.seconds() >= HOLD_CHECK_INTERVAL_SEC) {
                            if (distanceToHoldMm > errorAtCheckStartMm
                                    + HOLD_MAX_ERROR_GROWTH_MM) {
                                holdFault = true;
                            } else if (distanceToHoldMm < errorAtCheckStartMm) {
                                // Lower the baseline only when we really got
                                // closer. Never raise it while drifting away.
                                errorAtCheckStartMm = distanceToHoldMm;
                            }
                            holdCheckTimer.reset();
                        }
                    } else if (distanceToHoldMm <= HOLD_CHECK_MIN_ERROR_MM) {
                        checkingHoldProgress = false;
                    }

                    if (holdFault) {
                        setMecanumPower(0.0, 0.0, 0.0, 1.0);
                        mode = "HOLD STOPPED: position error grew";
                    } else {
                        setMecanumPower(holdForward, holdRight, holdClockwise,
                                HOLD_MAX_POWER);
                        mode = "HOLDING";
                    }
                } else {
                    // If the Pinpoint is calibrating or reports a fault, do
                    // not move automatically using an unreliable pose.
                    setMecanumPower(0.0, 0.0, 0.0, 1.0);
                    mode = "WAITING FOR PINPOINT";
                }

                // Recalculate target direction from the latest robot pose.
                // This runs while driving and while position hold is active.
                updateTurretAim(xMm, yMm, headingDeg, poseReady);

                telemetry.addData("Relative pose (x, y, theta)",
                        "(%.2f mm, %.2f mm, %.2f deg)",
                        xMm, yMm, headingDeg);
                telemetry.addData("Look target (x, y)", "(%.1f mm, %.1f mm)",
                        TARGET_X_MM, TARGET_Y_MM);
                telemetry.addData("Commanded look point (x, y)",
                        "(%.1f mm, %.1f mm)",
                        commandedLookXmm, commandedLookYmm);
                telemetry.addData("Turret aim status", aimStatus);
                telemetry.addData("Turret angle: target / command",
                        "%.1f / %.1f deg", desiredTurretDeg, commandedTurretDeg);
                telemetry.addData("Servo command (both)", "%.4f",
                        servoPositionFor(commandedTurretDeg));
                telemetry.addData("Target bearing / range", "%.1f deg / %.1f mm",
                        targetBearingDeg, targetDistanceMm);
                telemetry.addData("Turret pivot (x, y)", "(%.1f mm, %.1f mm)",
                        pivotXmm, pivotYmm);
                telemetry.addData("Turret allowed range", "+/-%.0f deg",
                        MAX_TURRET_DEG);
                telemetry.addData("Saved hold pose", "(%.2f mm, %.2f mm, %.2f deg)",
                        holdXmm, holdYmm, holdHeadingDeg);
                telemetry.addData("Drive mode", mode);
                telemetry.addData("Straight heading target / error",
                        "%.2f / %.2f deg", driveHeadingTargetDeg,
                        straightHeadingErrorDeg);
                telemetry.addData("Straight turn correction", "%.3f",
                        straightTurnCorrection);
                telemetry.addData("Pinpoint status", status);
                telemetry.addData("Forward error / command", "%.1f mm / %.3f",
                        debugForwardErrorMm, debugForwardCommand);
                telemetry.addData("Forward speed", "%.1f mm/s",
                        debugForwardVelocityMmPerSec);
                telemetry.addData("Distance to hold", "%.1f mm",
                        debugDistanceToHoldMm);
                telemetry.addData("Encoder reversed (X, Y)", "%s, %s",
                        REVERSE_X_ENCODER, REVERSE_Y_ENCODER);
                telemetry.addData("Code revision", "Aim + straight strafe 4");
                telemetry.update();
            }
        } finally {
            // Stop every drive motor whenever the OpMode stops.
            setMecanumPower(0.0, 0.0, 0.0, 1.0);
        }
    }

    private void updateTurretAim(double robotXmm, double robotYmm,
                                 double robotHeadingDeg, boolean poseReady) {
        if (!poseReady) {
            // Keep the last safe servo command when the position is unknown.
            aimStatus = "WAITING FOR VALID POSE";
            return;
        }

        // The Pinpoint pose is for robot center. If the turret pivot is not
        // at the center, rotate its fixed robot-relative offset into the
        // START coordinate frame before computing the bearing to the target.
        double headingRad = Math.toRadians(robotHeadingDeg);
        pivotXmm = robotXmm
                + Math.cos(headingRad) * TURRET_PIVOT_FORWARD_MM
                - Math.sin(headingRad) * TURRET_PIVOT_LEFT_MM;
        pivotYmm = robotYmm
                + Math.sin(headingRad) * TURRET_PIVOT_FORWARD_MM
                + Math.cos(headingRad) * TURRET_PIVOT_LEFT_MM;

        double deltaXmm = TARGET_X_MM - pivotXmm;
        double deltaYmm = TARGET_Y_MM - pivotYmm;
        targetDistanceMm = Math.hypot(deltaXmm, deltaYmm);
        if (targetDistanceMm < MIN_TARGET_DISTANCE_MM) {
            // atan2(0, 0) has no useful aiming direction. Hold the turret.
            aimStatus = "TARGET TOO CLOSE TO TURRET PIVOT";
            return;
        }

        // atan2 returns the field bearing from turret pivot to the target.
        // Subtract robot heading to get the angle relative to robot forward.
        // Subtract the barrel's home offset to get the angle the servos need.
        // Positive angles turn left/counterclockwise in this coordinate frame.
        targetBearingDeg = Math.toDegrees(Math.atan2(deltaYmm, deltaXmm));
        desiredTurretDeg = wrapDegrees(targetBearingDeg
                - robotHeadingDeg - TURRET_HOME_BARREL_ANGLE_DEG);

        // Angles 30, 390, and -330 degrees all point in the same direction.
        // Choose the equivalent angle inside +/-400 that moves the servos
        // the least from their last command. This avoids needless full turns.
        double reachableTurretDeg = nearestReachableTurretAngle(desiredTurretDeg);
        if (!Double.isFinite(reachableTurretDeg)) {
            aimStatus = "NO ANGLE WITHIN TURRET LIMITS";
            return;
        }

        double changeDeg = Math.abs(reachableTurretDeg - commandedTurretDeg);
        if (changeDeg >= AIM_UPDATE_THRESHOLD_DEG) {
            commandTurret(reachableTurretDeg);
        }
        aimStatus = changeDeg > 180.0
                ? "LARGE TURN COMMANDED; AIM MAY SWEEP AWAY"
                : "TRACKING COMMAND SENT";

        // A second (x, y) readout: the point on a circle through the target
        // where the COMMANDED barrel direction would intersect that circle.
        // This is only a commanded estimate, not measured servo feedback.
        double commandedWorldDeg = robotHeadingDeg
                + TURRET_HOME_BARREL_ANGLE_DEG + commandedTurretDeg;
        double commandedWorldRad = Math.toRadians(commandedWorldDeg);
        commandedLookXmm = pivotXmm
                + targetDistanceMm * Math.cos(commandedWorldRad);
        commandedLookYmm = pivotYmm
                + targetDistanceMm * Math.sin(commandedWorldRad);
    }

    private double nearestReachableTurretAngle(double wrappedDesiredDeg) {
        double bestAngle = Double.NaN;
        double leastTravel = Double.POSITIVE_INFINITY;
        for (int turns = -2; turns <= 2; turns++) {
            double candidate = wrappedDesiredDeg + turns * FULL_TURN_DEG;
            if (Math.abs(candidate) > MAX_TURRET_DEG) continue;
            double travel = Math.abs(candidate - commandedTurretDeg);
            if (travel < leastTravel) {
                leastTravel = travel;
                bestAngle = candidate;
            }
        }
        return bestAngle;
    }

    private void commandTurret(double turretDegrees) {
        commandedTurretDeg = turretDegrees;
        double servoPosition = servoPositionFor(turretDegrees);
        // Both servos get the same logical position. turret2's configured
        // direction above accounts for a mirrored mechanical installation.
        turret1.setPosition(servoPosition);
        turret2.setPosition(servoPosition);
    }

    private double servoPositionFor(double turretDegrees) {
        // A 1:1.5 gear relationship means servo rotation is 1.5 times the
        // turret rotation. Servo position 0.5 is its 5-turn midpoint.
        return HOME_POSITION + turretDegrees * SERVO_DEG_PER_TURRET_DEG
                / SERVO_TRAVEL_DEG;
    }

    private void configureMotor(DcMotor motor, boolean reverse) {
        motor.setDirection(reverse ? DcMotor.Direction.REVERSE
                : DcMotor.Direction.FORWARD);
        // BRAKE resists rolling when power is zero, but pose hold is the
        // active correction that drives back after an external push.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private double deadband(double stickValue) {
        return Math.abs(stickValue) < STICK_DEADBAND ? 0.0 : stickValue;
    }

    private double wrapDegrees(double angle) {
        // Choose the shortest heading correction near +/-180 degrees.
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    private double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private void setMecanumPower(double forward, double right,
                                 double clockwise, double limit) {
        // Standard X-pattern mecanum mixing. "Up" means front and "down"
        // means rear in the motor names supplied in the robot configuration.
        double leftUpPower = forward + right + clockwise;
        double rightUpPower = forward - right - clockwise;
        double leftDownPower = forward - right + clockwise;
        double rightDownPower = forward + right - clockwise;

        // Scale all four equally if any exceeds the requested power limit.
        // Manual driving uses 1.0; automatic holding uses a smaller limit.
        double largest = Math.max(Math.abs(leftUpPower), Math.abs(rightUpPower));
        largest = Math.max(largest, Math.abs(leftDownPower));
        largest = Math.max(largest, Math.abs(rightDownPower));
        double scale = largest > limit ? limit / largest : 1.0;

        leftUp.setPower(leftUpPower * scale);
        rightUp.setPower(rightUpPower * scale);
        leftDown.setPower(leftDownPower * scale);
        rightDown.setPower(rightDownPower * scale);
    }
}
