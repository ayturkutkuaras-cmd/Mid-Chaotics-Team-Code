package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Two Motors, Turret, and Hood", group = "TeleOp")
public class TwoMotorsTurretHood extends LinearOpMode {

    // Match these names to your Robot Configuration motor names (ports 1 and 2).
    private DcMotorEx motor1;
    private DcMotorEx motor2;

    // Match these names to your Robot Configuration servo names.
    private Servo turretServo1;
    private Servo turretServo2;
    private Servo hoodServo;

    // A bare REV HD Hex motor has 28 encoder counts per motor-shaft revolution.
    // This assumes no gearbox or extra gear reduction after the motor.
    private static final double COUNTS_PER_REVOLUTION = 28.0;

    // The bare motor's listed free speed is about 6000 RPM. Loaded speed is lower.
    private static final double MAX_RPM = 6000.0;
    private static final double RPM_STEP = 100.0;

    // Servo positions are from 0.0 to 1.0. These are example values to tune.
    private static final double TURRET_START = 0.50;

    // Tune these two positions so the turret moves exactly 360 degrees
    // between them. The values below are only starting examples.
    private static final double TURRET_END = 0.70;

    // Replace these example positions with your tuned hood positions.
    // Your requested setup: hood up for low shots and down for high shots.
    private static final double HOOD_LOW = 0.20;
    private static final double HOOD_MID = 0.50;
    private static final double HOOD_HIGH = 0.80;

    private double targetRpm = 0.0; // Starts stopped.
    private boolean reversed = false;
    private double turretPosition = TURRET_START;
    private boolean turretAtEnd = false;
    private int hoodMode = 0; // 0 = low, 1 = mid, 2 = high.

    // Remember button states so a held button counts as one press.
    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousA = false;
    private boolean previousRightBumper = false;

    @Override
    public void runOpMode() {
        // Connect the code to the configured hardware names.
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        turretServo1 = hardwareMap.get(Servo.class, "turret1");
        turretServo2 = hardwareMap.get(Servo.class, "turret2");
        hoodServo = hardwareMap.get(Servo.class, "hood");

        // Use the motor encoders for speed control.
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Motor 2 is mounted so it must turn opposite to motor 1.
        // The D-pad left/right control still reverses the whole pair.
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);

        // Set starting positions for the servos.
        turretServo1.setPosition(turretPosition);
        turretServo2.setPosition(turretPosition);
        setHoodPosition();

        telemetry.addLine("D-pad up/down: change RPM");
        telemetry.addLine("D-pad left/right: reverse / forward");
        telemetry.addLine("A: move turret one calibrated turn");
        telemetry.addLine("Right bumper: cycle hood mode");
        telemetry.addLine("Press Play when ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Change target speed once each time up or down is pressed.
            if (gamepad1.dpad_up && !previousUp) {
                targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
            }
            if (gamepad1.dpad_down && !previousDown) {
                targetRpm = Math.max(0.0, targetRpm - RPM_STEP);
            }
            previousUp = gamepad1.dpad_up;
            previousDown = gamepad1.dpad_down;

            // Right means forward; left means reverse.
            if (gamepad1.dpad_right) reversed = false;
            if (gamepad1.dpad_left) reversed = true;

            // FTC setVelocity uses encoder counts per second.
            // Convert requested RPM, then send the same speed command to both motors.
            double countsPerSecond = targetRpm * COUNTS_PER_REVOLUTION / 60.0;
            if (reversed) countsPerSecond = -countsPerSecond;
            motor1.setVelocity(countsPerSecond);
            motor2.setVelocity(countsPerSecond);

            // A moves between the two calibrated positions. Each press makes
            // one full turret turn; the direction alternates on each press.
            if (gamepad1.a && !previousA) {
                turretAtEnd = !turretAtEnd;
                turretPosition = turretAtEnd ? TURRET_END : TURRET_START;
                turretServo1.setPosition(turretPosition);
                turretServo2.setPosition(turretPosition);
            }
            previousA = gamepad1.a;

            // Cycle hood mode: low -> mid -> high -> low.
            if (gamepad1.right_bumper && !previousRightBumper) {
                hoodMode = (hoodMode + 1) % 3;
                setHoodPosition();
            }
            previousRightBumper = gamepad1.right_bumper;

            // Show current settings on the Driver Station screen.
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Direction", reversed ? "Reverse" : "Forward");
            telemetry.addData("Turret command", "%.2f", turretPosition);
            telemetry.addData("Hood mode", hoodMode == 0 ? "Low" :
                    hoodMode == 1 ? "Mid" : "High");
            telemetry.update();
        }

        // Stop the motors when the OpMode ends.
        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
    }

    // Send the selected hood position to its servo.
    private void setHoodPosition() {
        if (hoodMode == 0) {
            hoodServo.setPosition(HOOD_LOW);
        } else if (hoodMode == 1) {
            hoodServo.setPosition(HOOD_MID);
        } else {
            hoodServo.setPosition(HOOD_HIGH);
        }
    }
}
