package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Two separate motor on/off controls with one shared RPM setting.
 *
 * A: toggle motor1 on or off.
 * B: toggle motor2 on or off.
 * Y: reverse the running direction of BOTH motors.
 * D-pad up/down: raise/lower the shared RPM target.
 *
 * This is a separate OpMode. It does not use the turret, hood, or drive motors.
 */
@TeleOp(name = "Two Motors Independent RPM", group = "TeleOp")
public class TwoMotorIndependentRPM extends LinearOpMode {

    // In the Driver Station robot configuration, name the two motors exactly
    // "motor1" and "motor2". Their Control Hub port numbers are selected in
    // that configuration, not here in Java.
    private static final String MOTOR_1_NAME = "motor1";
    private static final String MOTOR_2_NAME = "motor2";

    // Set either constant to true if that motor's normal physical direction
    // is backward. Y still reverses BOTH motors from these base directions.
    private static final boolean REVERSE_MOTOR_1 = false;
    private static final boolean REVERSE_MOTOR_2 = false;

    // Bare REV HD Hex motors have 28 encoder counts per motor-shaft turn.
    // This assumes your earlier 1:1 setup with no gearbox. Both motor encoder
    // cables must be plugged in for RPM control and measured RPM to work.
    private static final double ENCODER_COUNTS_PER_REV = 28.0;

    private static final double MIN_RPM = 100.0;
    private static final double MAX_RPM = 6000.0;
    private static final double START_RPM = 100.0;
    private static final double RPM_STEP = 100.0;

    // A press changes RPM immediately. Holding a D-pad button starts repeating
    // after 0.4 seconds, then makes another step every 0.12 seconds.
    private static final double REPEAT_DELAY_SECONDS = 0.40;
    private static final double REPEAT_INTERVAL_SECONDS = 0.12;

    @Override
    public void runOpMode() {
        DcMotorEx motor1 = hardwareMap.get(DcMotorEx.class, MOTOR_1_NAME);
        DcMotorEx motor2 = hardwareMap.get(DcMotorEx.class, MOTOR_2_NAME);

        // These constants correct the two motors independently for how they
        // are mounted. The Y button changes the signed speed later, so it
        // reverses both regardless of the base directions chosen here.
        motor1.setDirection(REVERSE_MOTOR_1
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor2.setDirection(REVERSE_MOTOR_2
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        // RUN_USING_ENCODER lets setVelocity control motor-shaft speed.
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setVelocity(0.0);
        motor2.setVelocity(0.0);

        double selectedRpm = START_RPM;
        boolean motor1On = false;
        boolean motor2On = false;
        boolean reverseBoth = false;

        // Store last loop's buttons so A, B, and Y trigger ONCE per press.
        // Without this, one held press could toggle hundreds of times.
        boolean lastA = false;
        boolean lastB = false;
        boolean lastY = false;
        int lastDpadDirection = 0;
        ElapsedTime dpadHoldTimer = new ElapsedTime();
        ElapsedTime dpadRepeatTimer = new ElapsedTime();

        telemetry.addLine("A: motor1 on/off   B: motor2 on/off");
        telemetry.addLine("Y: reverse both   D-pad up/down: RPM");
        telemetry.addData("Starting RPM", "%.0f", selectedRpm);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        try {
            while (opModeIsActive()) {
                // "&& !lastA" means the button just changed from released
                // to pressed. Each motor keeps its own on/off state.
                if (gamepad1.a && !lastA) motor1On = !motor1On;
                if (gamepad1.b && !lastB) motor2On = !motor2On;
                if (gamepad1.y && !lastY) reverseBoth = !reverseBoth;
                lastA = gamepad1.a;
                lastB = gamepad1.b;
                lastY = gamepad1.y;

                // +1 means up, -1 means down, 0 means neither (or both).
                int dpadDirection = gamepad1.dpad_up == gamepad1.dpad_down
                        ? 0 : (gamepad1.dpad_up ? 1 : -1);
                boolean newDpadPress = dpadDirection != 0
                        && dpadDirection != lastDpadDirection;
                boolean heldLongEnough = dpadDirection != 0
                        && dpadHoldTimer.seconds() >= REPEAT_DELAY_SECONDS
                        && dpadRepeatTimer.seconds() >= REPEAT_INTERVAL_SECONDS;

                if (newDpadPress) {
                    selectedRpm = clampRpm(selectedRpm + dpadDirection * RPM_STEP);
                    dpadHoldTimer.reset();
                    dpadRepeatTimer.reset();
                } else if (heldLongEnough) {
                    selectedRpm = clampRpm(selectedRpm + dpadDirection * RPM_STEP);
                    dpadRepeatTimer.reset();
                }
                lastDpadDirection = dpadDirection;

                // setVelocity takes encoder counts per SECOND, not RPM.
                // At 100 RPM: 100 * 28 / 60 = about 46.7 counts/second.
                double targetCountsPerSecond =
                        selectedRpm * ENCODER_COUNTS_PER_REV / 60.0;
                double directionSign = reverseBoth ? -1.0 : 1.0;
                motor1.setVelocity(motor1On
                        ? directionSign * targetCountsPerSecond : 0.0);
                motor2.setVelocity(motor2On
                        ? directionSign * targetCountsPerSecond : 0.0);

                // getVelocity reads the encoder. Absolute value displays
                // speed as a positive RPM; direction is shown separately.
                double actualMotor1Rpm = Math.abs(motor1.getVelocity())
                        * 60.0 / ENCODER_COUNTS_PER_REV;
                double actualMotor2Rpm = Math.abs(motor2.getVelocity())
                        * 60.0 / ENCODER_COUNTS_PER_REV;

                telemetry.addData("Shared target RPM", "%.0f", selectedRpm);
                telemetry.addData("Direction", reverseBoth ? "REVERSE" : "FORWARD");
                telemetry.addData("motor1", "%s | measured %.0f RPM",
                        motor1On ? "ON" : "OFF", actualMotor1Rpm);
                telemetry.addData("motor2", "%s | measured %.0f RPM",
                        motor2On ? "ON" : "OFF", actualMotor2Rpm);
                telemetry.addData("motor1 base reversed", REVERSE_MOTOR_1);
                telemetry.addData("motor2 base reversed", REVERSE_MOTOR_2);
                telemetry.update();

                // Avoid an unnecessary tight loop while still checking the
                // controller often enough for responsive button presses.
                sleep(10);
            }
        } finally {
            // Always stop both motors when the Driver presses STOP.
            motor1.setVelocity(0.0);
            motor2.setVelocity(0.0);
        }
    }

    private double clampRpm(double rpm) {
        // Keep the selected setting in the requested 100-6000 RPM range.
        return Math.max(MIN_RPM, Math.min(MAX_RPM, rpm));
    }
}
