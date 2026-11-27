package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter and Manual Hood", group = "TeleOp")
public class ShooterManualHood extends LinearOpMode {

    // Configure the shooter motors as "motor1" and "motor2" on motor ports 1/2.
    private DcMotorEx motor1;
    private DcMotorEx motor2;

    // Configure the hood servo with the name "hood" on a servo port.
    private Servo hood;

    // Bare REV HD Hex motor encoder: 28 counts for one motor-shaft turn.
    // The shooter motors were described as having no gearbox.
    private static final double COUNTS_PER_MOTOR_REV = 28.0;
    private static final double MIN_SHOOTER_RPM = 1000.0;
    private static final double MAX_SHOOTER_RPM = 6000.0;
    private static final double RPM_STEP = 100.0;

    // Wait for both motors to slow below this speed before changing direction.
    private static final double REVERSE_THRESHOLD_RPM = 150.0;

    // Based on your earlier description: one full hood-servo turn is 360 deg.
    // The 7.65:1 reduction means 7.65 servo degrees make 1 hood degree.
    // If your hood servo actually has FIVE full turns in position mode,
    // change HOOD_SERVO_TRAVEL_DEG from 360.0 to 1800.0.
    private static final double HOOD_SERVO_TRAVEL_DEG = 360.0;
    private static final double HOOD_REDUCTION = 7.65;
    private static final double HOOD_SPEED_DEG_PER_SEC = 30.0;

    // These are starting software limits. Change them after finding your
    // hood's safe mechanical endpoints. The previous setup used 0.20 for up.
    private static final double HOOD_MIN_POSITION = 0.20;
    private static final double HOOD_MAX_POSITION = 1.00;
    private static final double HOOD_START_POSITION = 0.50;

    private double selectedRpm = MIN_SHOOTER_RPM;
    private boolean shooterRunning = false;
    private boolean reversed = false;
    private boolean changingDirection = false;
    private double hoodPosition = HOOD_START_POSITION;

    // Remember press states so A/B and left/right act once per press.
    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousLeft = false;
    private boolean previousRight = false;

    @Override
    public void runOpMode() {
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        hood = hardwareMap.get(Servo.class, "hood");

        // Use encoder feedback for motor speed control.
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Motor 2 was mounted opposite to motor 1 in your earlier setup.
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);

        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
        hood.setPosition(hoodPosition);

        telemetry.addLine("A: shooter on/off");
        telemetry.addLine("B: reverse shooter direction");
        telemetry.addLine("D-pad left/right: shooter RPM -/+ 100");
        telemetry.addLine("Hold D-pad up/down: hood up/down");
        telemetry.update();
        waitForStart();

        ElapsedTime hoodTimer = new ElapsedTime();
        while (opModeIsActive()) {
            // Measure real time so hood movement does not depend on loop speed.
            double seconds = hoodTimer.seconds();
            hoodTimer.reset();

            // A toggles the shooter on or off. It starts at the selected RPM.
            if (gamepad1.a && !previousA) {
                shooterRunning = !shooterRunning;
                if (!shooterRunning) changingDirection = false;
            }
            previousA = gamepad1.a;

            // B chooses the opposite shooter direction. If the motors are
            // running, stop them first and then start in the new direction.
            if (gamepad1.b && !previousB) {
                reversed = !reversed;
                changingDirection = shooterRunning;
            }
            previousB = gamepad1.b;

            // Left lowers and right raises the selected RPM once per press.
            if (gamepad1.dpad_left && !previousLeft) {
                selectedRpm = Math.max(MIN_SHOOTER_RPM,
                        selectedRpm - RPM_STEP);
            }
            if (gamepad1.dpad_right && !previousRight) {
                selectedRpm = Math.min(MAX_SHOOTER_RPM,
                        selectedRpm + RPM_STEP);
            }
            previousLeft = gamepad1.dpad_left;
            previousRight = gamepad1.dpad_right;

            double actualRpm1 = Math.abs(motor1.getVelocity())
                    * 60.0 / COUNTS_PER_MOTOR_REV;
            double actualRpm2 = Math.abs(motor2.getVelocity())
                    * 60.0 / COUNTS_PER_MOTOR_REV;

            // A direction change is complete only after BOTH motors slow.
            if (changingDirection && actualRpm1 < REVERSE_THRESHOLD_RPM
                    && actualRpm2 < REVERSE_THRESHOLD_RPM) {
                changingDirection = false;
            }

            // FTC setVelocity uses encoder counts per second, not RPM.
            double shooterVelocity = 0.0;
            if (shooterRunning && !changingDirection) {
                shooterVelocity = selectedRpm * COUNTS_PER_MOTOR_REV / 60.0;
                if (reversed) shooterVelocity = -shooterVelocity;
            }
            motor1.setVelocity(shooterVelocity);
            motor2.setVelocity(shooterVelocity);

            // Holding up moves the hood up; holding down moves it down.
            // In the previous hood setup, smaller servo values raised it.
            double hoodDegrees = 0.0;
            if (gamepad1.dpad_up && !gamepad1.dpad_down) {
                hoodDegrees = -HOOD_SPEED_DEG_PER_SEC * seconds;
            } else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
                hoodDegrees = HOOD_SPEED_DEG_PER_SEC * seconds;
            }

            // Convert desired HOOD angle into servo position using 7.65:1.
            // Clamp the command so it stays within the configured safe range.
            if (hoodDegrees != 0.0) {
                double positionChange = hoodDegrees * HOOD_REDUCTION
                        / HOOD_SERVO_TRAVEL_DEG;
                hoodPosition = Math.max(HOOD_MIN_POSITION,
                        Math.min(HOOD_MAX_POSITION,
                                hoodPosition + positionChange));
                hood.setPosition(hoodPosition);
            }

            telemetry.addData("Shooter", shooterRunning ? "On" : "Off");
            telemetry.addData("Direction", reversed ? "Reverse" : "Forward");
            telemetry.addData("Changing direction", changingDirection);
            telemetry.addData("Selected RPM", "%.0f", selectedRpm);
            telemetry.addData("Motor 1 actual RPM", "%.0f", actualRpm1);
            telemetry.addData("Motor 2 actual RPM", "%.0f", actualRpm2);
            telemetry.addData("Hood servo position", "%.3f", hoodPosition);
            telemetry.update();
            sleep(10);
        }

        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);
    }
}
