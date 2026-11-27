package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Motors, Turret, Hood, Intake", group = "TeleOp")
public class TwoMotorsTurretHoodIntake extends LinearOpMode {

    // Match these names to your Robot Configuration motor names (ports 1 and 2).
    private DcMotorEx motor1;
    private DcMotorEx motor2;

    // Third bare REV HD Hex motor for the intake. Configure it as "intake".
    // Use an available Control Hub motor port, such as port 0 or port 3.
    private DcMotorEx intakeMotor;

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

    // The intake starts at this target speed when B first turns it on.
    // Y and X change this target in steps of 100 RPM.
    private static final double INTAKE_START_RPM = 1000.0;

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
    private double intakeRpm = INTAKE_START_RPM;
    private boolean intakeRunning = false;
    private double turretPosition = TURRET_START;
    private boolean turretAtEnd = false;
    private int hoodMode = 0; // 0 = low, 1 = mid, 2 = high.

    // Remember button states so a held button counts as one press.
    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousA = false;
    private boolean previousRightBumper = false;
    private boolean previousB = false;
    private boolean previousY = false;
    private boolean previousX = false;

    @Override
    public void runOpMode() {
        // Connect the code to the configured hardware names.
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        turretServo1 = hardwareMap.get(Servo.class, "turret1");
        turretServo2 = hardwareMap.get(Servo.class, "turret2");
        hoodServo = hardwareMap.get(Servo.class, "hood");

        // Use the motor encoders for speed control.
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Motor 2 is mounted so it must turn opposite to motor 1.
        // The D-pad left/right control still reverses the whole pair.
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);

        // Change this to REVERSE if your intake pulls game pieces out instead of in.
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        intakeMotor.setVelocity(0.0); // Keep intake stopped until B is pressed.

        // Set starting positions for the servos.
        turretServo1.setPosition(turretPosition);
        turretServo2.setPosition(turretPosition);
        setHoodPosition();

        telemetry.addLine("D-pad up/down: change RPM");
        telemetry.addLine("D-pad left/right: reverse / forward");
        telemetry.addLine("A: move turret one calibrated turn");
        telemetry.addLine("Right bumper: cycle hood mode");
        telemetry.addLine("B: intake on/off; Y/X: intake RPM up/down");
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

            // Press B once to start the intake; press it again to stop.
            if (gamepad1.b && !previousB) {
                intakeRunning = !intakeRunning;
            }
            previousB = gamepad1.b;

            // Increase or decrease the saved intake target once per button press.
            if (gamepad1.y && !previousY) {
                intakeRpm = Math.min(MAX_RPM, intakeRpm + RPM_STEP);
            }
            if (gamepad1.x && !previousX) {
                intakeRpm = Math.max(0.0, intakeRpm - RPM_STEP);
            }
            previousY = gamepad1.y;
            previousX = gamepad1.x;

            // Convert intake RPM to encoder counts per second. At zero RPM,
            // or when B has switched the intake off, command the motor to stop.
            double intakeCountsPerSecond = intakeRunning
                    ? intakeRpm * COUNTS_PER_REVOLUTION / 60.0 : 0.0;
            intakeMotor.setVelocity(intakeCountsPerSecond);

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
            telemetry.addData("Intake", intakeRunning ? "On" : "Off");
            telemetry.addData("Intake target RPM", "%.0f", intakeRpm);
            telemetry.addData("Turret command", "%.2f", turretPosition);
            telemetry.addData("Hood mode", hoodMode == 0 ? "Low" :
                    hoodMode == 1 ? "Mid" : "High");
            telemetry.update();
        }

        // Stop the motors when the OpMode ends.
        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
        intakeMotor.setVelocity(0.0);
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
