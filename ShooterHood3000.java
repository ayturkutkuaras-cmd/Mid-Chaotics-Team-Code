package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Shooter and Hood 3000 RPM", group = "TeleOp")
public class ShooterHood3000 extends LinearOpMode {

    // Configure these as "motor1" and "motor2" on Control Hub motor ports 1 and 2.
    private DcMotorEx motor1;
    private DcMotorEx motor2;

    // Configure the hood servo with the name "hood".
    private Servo hoodServo;

    // A bare REV HD Hex motor encoder counts 28 ticks per motor-shaft turn.
    // Change this if you add a gearbox or use a different motor.
    private static final double COUNTS_PER_REVOLUTION = 28.0;
    private static final double SHOOTER_RPM = 3000.0;

    // Example hood positions. Replace them with your measured safe positions.
    private static final double HOOD_LOW = 0.20;
    private static final double HOOD_MID = 0.50;
    private static final double HOOD_HIGH = 0.80;

    // Negative RPM means reverse; positive RPM means forward; zero means stop.
    private double targetRpm = 0.0;
    private int hoodMode = 0; // 0 = low, 1 = mid, 2 = high.
    private boolean previousRightBumper = false;

    @Override
    public void runOpMode() {
        // Find hardware using the names in your Robot Configuration.
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        hoodServo = hardwareMap.get(Servo.class, "hood");

        // Use encoder feedback so setVelocity controls the requested RPM.
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Motor 2 is mounted opposite to motor 1, as in your previous code.
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);

        // Start both motors stopped and set the hood to low-shot mode.
        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
        setHoodPosition();

        telemetry.addLine("A: 3000 RPM reverse");
        telemetry.addLine("Y: 3000 RPM forward");
        telemetry.addLine("X: stop both motors");
        telemetry.addLine("Right bumper: next hood mode");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // A or Y selects a direction. The motors keep running until
            // another direction is chosen or X stops them.
            if (gamepad1.x) {
                targetRpm = 0.0;
            } else if (gamepad1.a) {
                targetRpm = -SHOOTER_RPM;
            } else if (gamepad1.y) {
                targetRpm = SHOOTER_RPM;
            }

            // setVelocity expects encoder counts per second, not RPM.
            // Both motors receive the same target value.
            double countsPerSecond = targetRpm * COUNTS_PER_REVOLUTION / 60.0;
            motor1.setVelocity(countsPerSecond);
            motor2.setVelocity(countsPerSecond);

            // Cycle hood modes once per press: low -> mid -> high -> low.
            if (gamepad1.right_bumper && !previousRightBumper) {
                hoodMode = (hoodMode + 1) % 3;
                setHoodPosition();
            }
            previousRightBumper = gamepad1.right_bumper;

            telemetry.addData("Shooter target RPM", "%.0f", targetRpm);
            telemetry.addData("Hood mode", hoodMode == 0 ? "Low" :
                    hoodMode == 1 ? "Mid" : "High");
            telemetry.update();
        }

        // Stop both motors when the OpMode stops.
        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
    }

    // Send the selected position to the hood servo.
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
