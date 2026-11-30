package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Robot-centric mecanum driving with Pinpoint position hold.
 *
 * Left stick: forward/backward and left/right movement.
 * Right stick X: clockwise/counterclockwise rotation.
 * While translating without a turn command, Pinpoint holds the heading so
 * small wheel differences do not make a sideways drive arc around.
 * With both sticks centered, the robot drives back toward the pose it had
 * when the driver last released the sticks.
 */
@TeleOp(name = "Pinpoint Mecanum Pose Hold", group = "TeleOp")
public class PinpointMecanumPoseHold extends LinearOpMode {

    // Names must exactly match the Robot Configuration on the Driver Station.
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String LEFT_UP_NAME = "leftup";       // front left
    private static final String RIGHT_UP_NAME = "rightup";     // front right
    private static final String LEFT_DOWN_NAME = "leftdown";   // rear left
    private static final String RIGHT_DOWN_NAME = "rightdown"; // rear right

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
    // the saved point should shrink. Remember the smallest error seen during
    // this hold attempt, so even gradual divergence eventually stops it.
    // Growth can mean a pod axis/sign or motor direction does not match.
    private static final double HOLD_CHECK_INTERVAL_SEC = 0.20;
    private static final double HOLD_MAX_ERROR_GROWTH_MM = 15.0;
    private static final double HOLD_CHECK_MIN_ERROR_MM = 20.0;

    private DcMotor leftUp;
    private DcMotor rightUp;
    private DcMotor leftDown;
    private DcMotor rightDown;

    @Override
    public void runOpMode() {
        // Connect the Java variables to the configured hardware.
        leftUp = hardwareMap.get(DcMotor.class, LEFT_UP_NAME);
        rightUp = hardwareMap.get(DcMotor.class, RIGHT_UP_NAME);
        leftDown = hardwareMap.get(DcMotor.class, LEFT_DOWN_NAME);
        rightDown = hardwareMap.get(DcMotor.class, RIGHT_DOWN_NAME);
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        configureMotor(leftUp, REVERSE_LEFT_UP_MOTOR);
        configureMotor(rightUp, REVERSE_RIGHT_UP_MOTOR);
        configureMotor(leftDown, REVERSE_LEFT_DOWN_MOTOR);
        configureMotor(rightDown, REVERSE_RIGHT_DOWN_MOTOR);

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
                                // Never raise the baseline while drifting
                                // away; this catches slow runaway too.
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

                telemetry.addData("Relative pose (x, y, theta)",
                        "(%.2f mm, %.2f mm, %.2f deg)",
                        xMm, yMm, headingDeg);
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
                telemetry.addData("Code revision", "PoseHold straight strafe 5");
                telemetry.update();
            }
        } finally {
            // Stop every drive motor whenever the OpMode stops.
            setMecanumPower(0.0, 0.0, 0.0, 1.0);
        }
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
