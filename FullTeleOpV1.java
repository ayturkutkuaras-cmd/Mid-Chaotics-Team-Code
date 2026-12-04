package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Robot-centric mecanum driving with Pinpoint heading correction.
 *
 * Left stick: forward/backward and left/right movement.
 * Right stick X: clockwise/counterclockwise rotation.
 * While translating without a turn command, Pinpoint holds the heading so
 * small wheel differences do not make a sideways drive arc around.
 * With both sticks centered, all four drive motors receive zero power.
 */
@TeleOp(name = "FullTeleOpV1", group = "TeleOp")
public class FullTeleOpV1 extends LinearOpMode {

    // Names must exactly match the Robot Configuration on the Driver Station.
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String LEFT_UP_NAME = "leftup";       // front left
    private static final String RIGHT_UP_NAME = "rightup";     // front right
    private static final String LEFT_DOWN_NAME = "leftdown";   // rear left
    private static final String RIGHT_DOWN_NAME = "rightdown"; // rear right
    private static final String INTAKE_NAME = "infu";
    private static final String FEED_NAME = "feed";
    private static final String SHOOT_1_NAME = "shoot1";
    private static final String SHOOT_2_NAME = "shoot2";
    private static final String HOOD_NAME = "hood";

    // The offsets you measured, in millimeters. Java uses a period, not a
    // comma, as the decimal separator.
    // X pod: sideways distance from robot center; left +, right -.
    // Y pod: forward/back distance from robot center; front +, rear -.
    private static final double X_POD_OFFSET_MM = -106.776;
    private static final double Y_POD_OFFSET_MM = -30.1835;

    // If pushing the robot forward makes X decrease, set REVERSE_X to true.
    // If pushing the robot left makes Y decrease, set REVERSE_Y to true.
    private static final boolean REVERSE_X_ENCODER = true;
    private static final boolean REVERSE_Y_ENCODER = false;

    // Switch this to true to drive as if the opposite end were the front.
    // It reverses left-stick translation. Right-stick rotation keeps the
    // same clockwise/counterclockwise direction.
    private static final boolean REVERSE_FRONT = false;

    // These are the usual motor directions for a direct-drive mecanum robot.
    // If pushing the left stick forward does not make ALL FOUR wheels drive
    // the robot forward, change the direction of the incorrect motor(s).
    // These settings are separate from REVERSE_FRONT above.
    private static final boolean REVERSE_LEFT_UP_MOTOR = false;
    private static final boolean REVERSE_RIGHT_UP_MOTOR = true;
    private static final boolean REVERSE_LEFT_DOWN_MOTOR = false;
    private static final boolean REVERSE_RIGHT_DOWN_MOTOR = true;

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

    // Mechanism values from the current project copy of FullTeleOpV1.
    private static final boolean REVERSE_INFU_MOTOR = true;
    private static final boolean REVERSE_FEED_MOTOR = false;
    private static final boolean REVERSE_SHOOT_1_MOTOR = false;
    private static final boolean REVERSE_SHOOT_2_MOTOR = true;
    private static final double INTAKE_RPM = 3000.0;
    private static final double OUTTAKE_RPM = 3000.0;
    private static final double SHOOT_INTAKE_RPM = 3000.0;
    private static final double FEED_RPM = 5000.0;
    private static final double SHOOTER_1_RPM = 3000.0;
    private static final double SHOOTER_2_RPM = 3000.0;
    private static final double INTAKE_COUNTS_PER_REV = 28.0;
    private static final double FEED_COUNTS_PER_REV = 28.0;
    private static final double SHOOTER_1_COUNTS_PER_REV = 28.0;
    private static final double SHOOTER_2_COUNTS_PER_REV = 28.0;
    private static final double SHOOT_INTAKE_DELAY_SEC = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.10;

    // Smaller hood servo positions raise the hood.
    private static final double HOOD_SERVO_TRAVEL_DEG = 360.0;
    private static final double HOOD_REDUCTION = 7.65;
    private static final double HOOD_SPEED_DEG_PER_SEC = 30.0;
    private static final double HOOD_MIN_POSITION = 0.20;
    private static final double HOOD_MAX_POSITION = 1.00;
    private static final double HOOD_START_POSITION = 0.50;

    private DcMotor leftUp;
    private DcMotor rightUp;
    private DcMotor leftDown;
    private DcMotor rightDown;
    private DcMotorEx infu;
    private DcMotorEx feed;
    private DcMotorEx shoot1;
    private DcMotorEx shoot2;
    private Servo hood;

    @Override
    public void runOpMode() {
        // Connect the Java variables to the configured hardware.
        leftUp = hardwareMap.get(DcMotor.class, LEFT_UP_NAME);
        rightUp = hardwareMap.get(DcMotor.class, RIGHT_UP_NAME);
        leftDown = hardwareMap.get(DcMotor.class, LEFT_DOWN_NAME);
        rightDown = hardwareMap.get(DcMotor.class, RIGHT_DOWN_NAME);
        infu = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        feed = hardwareMap.get(DcMotorEx.class, FEED_NAME);
        shoot1 = hardwareMap.get(DcMotorEx.class, SHOOT_1_NAME);
        shoot2 = hardwareMap.get(DcMotorEx.class, SHOOT_2_NAME);
        hood = hardwareMap.get(Servo.class, HOOD_NAME);
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        configureMotor(leftUp, REVERSE_LEFT_UP_MOTOR);
        configureMotor(rightUp, REVERSE_RIGHT_UP_MOTOR);
        configureMotor(leftDown, REVERSE_LEFT_DOWN_MOTOR);
        configureMotor(rightDown, REVERSE_RIGHT_DOWN_MOTOR);
        configureVelocityMotor(infu, REVERSE_INFU_MOTOR);
        configureVelocityMotor(feed, REVERSE_FEED_MOTOR);
        configureVelocityMotor(shoot1, REVERSE_SHOOT_1_MOTOR);
        configureVelocityMotor(shoot2, REVERSE_SHOOT_2_MOTOR);
        double hoodPosition = HOOD_START_POSITION;
        hood.setPosition(hoodPosition);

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
        telemetry.addLine("Left stick: forward/strafe. Right stick X: turn.");
        telemetry.addLine("L2: intake. X: outtake. R2: shoot. Y: zero pose.");
        telemetry.addLine("D-pad right: hood up. Left: hood down.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Reset the location to (0, 0, 0) and calibrate the Pinpoint IMU.
        // Do this only once while stationary. The calibration takes a short
        // time, so wait before reading the heading correction.
        pinpoint.resetPosAndIMU();
        sleep(300);

        // Heading to maintain while moving the left stick without turning.
        // After an intentional right-stick turn, the new heading becomes the
        // target for straight driving and strafing.
        double driveHeadingTargetDeg = 0.0;
        boolean headingTargetValid = false;
        boolean wasTurning = false;

        ElapsedTime shootTimer = new ElapsedTime();
        ElapsedTime hoodTimer = new ElapsedTime();
        boolean lastY = false;
        boolean wasShooting = false;

        try {
            while (opModeIsActive()) {
                double hoodSeconds = Math.min(0.1, hoodTimer.seconds());
                hoodTimer.reset();
                if (gamepad1.y && !lastY) {
                    pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0.0, 0.0,
                            AngleUnit.DEGREES, 0.0));
                    driveHeadingTargetDeg = 0.0;
                    headingTargetValid = false;
                }
                lastY = gamepad1.y;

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

                boolean driverMoving = forward != 0.0 || right != 0.0
                        || clockwise != 0.0;
                String mode;
                if (driverMoving) {
                    setMecanumPower(forward, right,
                            clockwise + straightTurnCorrection, 1.0);
                    mode = straightTurnCorrection != 0.0
                            ? "MANUAL + HEADING CORRECTION" : "MANUAL";
                } else {
                    // Pose hold is disabled: do not drive back to a saved pose.
                    setMecanumPower(0.0, 0.0, 0.0, 1.0);
                    mode = "IDLE";
                }

                // R2 has priority. It spins the feeder and shooter motors
                // first, then runs infu after the configured delay.
                boolean shooting = gamepad1.right_trigger > TRIGGER_THRESHOLD;
                if (shooting && !wasShooting) shootTimer.reset();
                wasShooting = shooting;
                double infuRpm = 0.0;
                if (shooting) {
                    setRpm(feed, FEED_RPM, FEED_COUNTS_PER_REV);
                    setRpm(shoot1, SHOOTER_1_RPM, SHOOTER_1_COUNTS_PER_REV);
                    setRpm(shoot2, SHOOTER_2_RPM, SHOOTER_2_COUNTS_PER_REV);
                    if (shootTimer.seconds() >= SHOOT_INTAKE_DELAY_SEC) {
                        infuRpm = SHOOT_INTAKE_RPM;
                    }
                } else {
                    setRpm(feed, 0.0, FEED_COUNTS_PER_REV);
                    setRpm(shoot1, 0.0, SHOOTER_1_COUNTS_PER_REV);
                    setRpm(shoot2, 0.0, SHOOTER_2_COUNTS_PER_REV);
                    if (gamepad1.x) infuRpm = -OUTTAKE_RPM;
                    else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
                        infuRpm = INTAKE_RPM;
                    }
                }
                setRpm(infu, infuRpm, INTAKE_COUNTS_PER_REV);

                // D-pad right raises the hood and left lowers it.
                double hoodDirection = gamepad1.dpad_right == gamepad1.dpad_left
                        ? 0.0 : (gamepad1.dpad_right ? -1.0 : 1.0);
                if (hoodDirection != 0.0) {
                    double positionStep = hoodDirection * HOOD_SPEED_DEG_PER_SEC
                            * hoodSeconds * HOOD_REDUCTION / HOOD_SERVO_TRAVEL_DEG;
                    hoodPosition = clamp(hoodPosition + positionStep,
                            HOOD_MIN_POSITION, HOOD_MAX_POSITION);
                    hood.setPosition(hoodPosition);
                }

                telemetry.addData("Relative pose (x, y, theta)",
                        "(%.2f mm, %.2f mm, %.2f deg)",
                        xMm, yMm, headingDeg);
                telemetry.addData("Drive mode", mode);
                telemetry.addData("Straight heading target / error",
                        "%.2f / %.2f deg", driveHeadingTargetDeg,
                        straightHeadingErrorDeg);
                telemetry.addData("Straight turn correction", "%.3f",
                        straightTurnCorrection);
                telemetry.addData("Pinpoint status", status);
                telemetry.addData("Encoder reversed (X, Y)", "%s, %s",
                        REVERSE_X_ENCODER, REVERSE_Y_ENCODER);
                telemetry.addData("Infu target RPM", "%.0f", infuRpm);
                telemetry.addData("Shooter", shooting
                        ? (shootTimer.seconds() >= SHOOT_INTAKE_DELAY_SEC
                        ? "SHOOTING + INTAKE" : "SPINNING UP") : "OFF");
                telemetry.addData("Hood position", "%.3f", hoodPosition);
                telemetry.addData("Code revision", "FullTeleOpV1 pose hold disabled");
                telemetry.update();
            }
        } finally {
            // Stop every drive motor whenever the OpMode stops.
            setMecanumPower(0.0, 0.0, 0.0, 1.0);
            infu.setVelocity(0.0);
            feed.setVelocity(0.0);
            shoot1.setVelocity(0.0);
            shoot2.setVelocity(0.0);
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

    private void configureVelocityMotor(DcMotorEx motor, boolean reverse) {
        motor.setDirection(reverse ? DcMotor.Direction.REVERSE
                : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0.0);
    }

    private void setRpm(DcMotorEx motor, double rpm, double countsPerRev) {
        motor.setVelocity(rpm * countsPerRev / 60.0);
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
