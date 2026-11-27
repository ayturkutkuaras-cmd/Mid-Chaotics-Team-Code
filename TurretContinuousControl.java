package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Turret Continuous Mode", group = "TeleOp")
public class TurretContinuousControl extends LinearOpMode {

    // Configure BOTH turret ports as Continuous Rotation Servos, named
    // "turret1" and "turret2", in the Driver Station Robot Configuration.
    private CRServo turret1;
    private CRServo turret2;

    // IMPORTANT: This number must be measured on your assembled turret.
    // It means: how fast the TURRET turns at power 1.0, after the 1.5:1
    // reduction. 200 is only a starting guess, not a servo specification.
    // Timed 360-degree turns and the Y return depend on this calibration.
    private static final double TURRET_DEG_PER_SEC_AT_FULL_POWER = 200.0;

    private static final double DPAD_SPEED_DEG_PER_SEC = 30.0;
    private static final double STICK_MIN_SPEED_DEG_PER_SEC = 30.0;
    private static final double STICK_MAX_SPEED_DEG_PER_SEC = 50.0;
    private static final double AUTO_SPEED_DEG_PER_SEC = 50.0;
    private static final double STICK_DEAD_ZONE = 0.15;

    // Change this if servo 2 must spin opposite to servo 1 to drive the
    // turret in the same direction. Check with the gears disconnected first.
    private static final boolean SERVO_2_REVERSED = false;

    // Continuous servos cannot report position. This angle is only an
    // estimate from commanded speed and elapsed time, so it can drift.
    private double estimatedAngleDegrees = 0.0;
    private double requestedSpeedDegreesPerSecond = 0.0;
    private double autoTargetDegrees = 0.0;
    private boolean autoMoving = false;

    // Each A/B/Y press starts one action. Holding a button does not repeat it.
    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousY = false;

    // After an automatic move, require the stick and D-pad to return to
    // neutral before allowing manual movement. This prevents extra turning.
    private boolean waitForManualNeutral = false;

    @Override
    public void runOpMode() {
        turret1 = hardwareMap.get(CRServo.class, "turret1");
        turret2 = hardwareMap.get(CRServo.class, "turret2");

        turret1.setDirection(DcMotorSimple.Direction.FORWARD);
        turret2.setDirection(SERVO_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        setBothPower(0.0);

        // Put the turret at your chosen starting angle BEFORE pressing INIT.
        // A continuous servo cannot move to a known home position by itself.
        estimatedAngleDegrees = 0.0;
        telemetry.addLine("Current turret position is the estimated zero");
        telemetry.addLine("D-pad left/right: about 30 deg/sec");
        telemetry.addLine("Right stick: about 30 to 50 deg/sec");
        telemetry.addLine("A/B: estimated 360-degree forward/reverse turn");
        telemetry.addLine("Y: estimated return to starting position");
        telemetry.addLine("X: stop immediately");
        telemetry.update();

        waitForStart();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            double seconds = timer.seconds();
            timer.reset();

            // Estimate how far the PREVIOUS command turned during this time.
            // This estimate is not feedback from the actual turret.
            estimatedAngleDegrees += requestedSpeedDegreesPerSecond * seconds;

            boolean newA = gamepad1.a && !previousA;
            boolean newB = gamepad1.b && !previousB;
            boolean newY = gamepad1.y && !previousY;
            previousA = gamepad1.a;
            previousB = gamepad1.b;
            previousY = gamepad1.y;

            boolean manualNeutral = !gamepad1.dpad_left
                    && !gamepad1.dpad_right
                    && Math.abs(gamepad1.right_stick_x) <= STICK_DEAD_ZONE;

            if (gamepad1.x) {
                // Emergency stop also cancels a timed move.
                autoMoving = false;
                waitForManualNeutral = true;
                requestedSpeedDegreesPerSecond = 0.0;
            } else {
                // A/B turn relative to the current estimated angle.
                // Y returns to the estimated angle recorded at INIT (zero).
                if (newY) {
                    autoTargetDegrees = 0.0;
                    autoMoving = true;
                    waitForManualNeutral = true;
                } else if (newA && !gamepad1.b) {
                    autoTargetDegrees = estimatedAngleDegrees + 360.0;
                    autoMoving = true;
                    waitForManualNeutral = true;
                } else if (newB && !gamepad1.a) {
                    autoTargetDegrees = estimatedAngleDegrees - 360.0;
                    autoMoving = true;
                    waitForManualNeutral = true;
                }

                if (autoMoving) {
                    double error = autoTargetDegrees - estimatedAngleDegrees;
                    if (Math.abs(error) <= AUTO_SPEED_DEG_PER_SEC * 0.01) {
                        autoMoving = false;
                        requestedSpeedDegreesPerSecond = 0.0;
                    } else {
                        requestedSpeedDegreesPerSecond = Math.copySign(
                                AUTO_SPEED_DEG_PER_SEC, error);
                    }
                } else {
                    if (manualNeutral) waitForManualNeutral = false;
                    requestedSpeedDegreesPerSecond = waitForManualNeutral
                            ? 0.0 : manualSpeed();
                }
            }

            // Convert approximate turret speed to servo power (-1.0 to 1.0).
            double power = requestedSpeedDegreesPerSecond
                    / TURRET_DEG_PER_SEC_AT_FULL_POWER;
            power = Math.max(-1.0, Math.min(1.0, power));
            setBothPower(power);

            telemetry.addData("Mode", autoMoving ? "Timed move" : "Manual");
            telemetry.addData("Estimated angle", "%.0f deg",
                    estimatedAngleDegrees);
            telemetry.addData("Speed command", "%.0f deg/sec",
                    requestedSpeedDegreesPerSecond);
            telemetry.addData("Servo power", "%.2f", power);
            telemetry.addData("Right stick X", "%.2f", gamepad1.right_stick_x);
            telemetry.update();
            sleep(10);
        }

        setBothPower(0.0);
    }

    private double manualSpeed() {
        double speed = 0.0;
        if (gamepad1.dpad_right) speed += DPAD_SPEED_DEG_PER_SEC;
        if (gamepad1.dpad_left) speed -= DPAD_SPEED_DEG_PER_SEC;

        double stickX = gamepad1.right_stick_x;
        double amount = Math.min(1.0, Math.abs(stickX));
        if (amount > STICK_DEAD_ZONE) {
            double fraction = (amount - STICK_DEAD_ZONE)
                    / (1.0 - STICK_DEAD_ZONE);
            double stickSpeed = STICK_MIN_SPEED_DEG_PER_SEC
                    + fraction * (STICK_MAX_SPEED_DEG_PER_SEC
                    - STICK_MIN_SPEED_DEG_PER_SEC);
            speed += Math.copySign(stickSpeed, stickX);
        }
        return Math.max(-STICK_MAX_SPEED_DEG_PER_SEC,
                Math.min(STICK_MAX_SPEED_DEG_PER_SEC, speed));
    }

    private void setBothPower(double power) {
        turret1.setPower(power);
        turret2.setPower(power);
    }
}
