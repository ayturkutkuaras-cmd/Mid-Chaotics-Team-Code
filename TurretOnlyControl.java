package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Turret Only Control", group = "TeleOp")
public class TurretOnlyControl extends LinearOpMode {

    // In Robot Configuration, name the two POSITION servos turret1 and turret2.
    // Program both goBILDA servos to Servo Mode (S), not Continuous Mode (C).
    private ServoImplEx turret1;
    private ServoImplEx turret2;

    // Each goBILDA 5-turn servo can travel about 1800 degrees over 500-2500 us.
    // The 1.5:1 gears require 1.5 servo degrees per turret degree.
    private static final double SERVO_TRAVEL_DEGREES = 1800.0;
    private static final double SERVO_TO_TURRET_RATIO = 1.5;

    // Both servos are commanded to their midpoint when you press INIT.
    // Align the turret mechanically at your desired zero when both are at 0.50.
    private static final double HOME_POSITION = 0.50;

    // Keep the turret within 400 degrees on either side of its zero point.
    // This is narrower than the servos' theoretical travel range.
    private static final double MAX_TURRET_OFFSET_DEGREES = 400.0;
    private static final double ONE_TURN_DEGREES = 360.0;

    // The unwind destination is sent immediately, so the servos move at
    // their maximum physical speed. This estimate only determines when
    // held manual input resumes; it does not limit servo movement speed.
    private static final double ESTIMATED_UNWIND_SPEED_DEG_PER_SEC = 200.0;
    private static final double UNWIND_WAIT_MARGIN_SECONDS = 0.25;

    private static final double DPAD_SPEED_DEG_PER_SEC = 60.0;
    private static final double STICK_MIN_SPEED_DEG_PER_SEC = 150.0;
    private static final double STICK_MAX_SPEED_DEG_PER_SEC = 200.0;
    private static final double STICK_DEAD_ZONE = 0.15;

    // Set true only if turret2 must spin the opposite way to help turret1.
    // Test this with the gears disconnected so the servos cannot fight.
    private static final boolean SERVO_2_REVERSED = false;

    // These are commanded angles relative to INIT, not measured turret angles.
    private double commandedDegrees = 0.0;
    private double virtualDegrees = 0.0;
    private boolean travelLimitReached = false;
    private boolean unwinding = false;
    private double unwindWaitSeconds = 0.0;
    private final ElapsedTime unwindTimer = new ElapsedTime();
    private String moveState = "Ready";

    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousY = false;

    @Override
    public void runOpMode() {
        turret1 = hardwareMap.get(ServoImplEx.class, "turret1");
        turret2 = hardwareMap.get(ServoImplEx.class, "turret2");

        // Use the full signal range specified for goBILDA 5-turn servos.
        PwmControl.PwmRange fullRange = new PwmControl.PwmRange(500, 2500);
        turret1.setPwmRange(fullRange);
        turret2.setPwmRange(fullRange);

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(SERVO_2_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // INIT sends both servo shafts to the midpoint and calls that zero.
        // Without a turret encoder, code cannot read the turret's actual angle.
        commandedDegrees = 0.0;
        virtualDegrees = 0.0;
        commandBothServos();

        telemetry.addLine("INIT: move both servos to the zero midpoint");
        telemetry.addLine("D-pad left/right: hold for 60 deg/sec");
        telemetry.addLine("Right stick: hold for 60 to 100 deg/sec");
        telemetry.addLine("A/B: move 360 deg forward/reverse");
        telemetry.addLine("Y: return to zero");
        telemetry.addLine("Turret range: -400 to +400 deg");
        telemetry.addLine("At a limit, turret unwinds to the same heading");
        telemetry.update();
        waitForStart();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            // Use the FULL elapsed time. Capping it made held controls slower
            // whenever telemetry or the phone made a loop take extra time.
            double seconds = timer.seconds();
            timer.reset();

            boolean newA = gamepad1.a && !previousA;
            boolean newB = gamepad1.b && !previousB;
            boolean newY = gamepad1.y && !previousY;
            previousA = gamepad1.a;
            previousB = gamepad1.b;
            previousY = gamepad1.y;

            double stickX = gamepad1.right_stick_x;

            // Once the estimated physical unwind time ends, continue reading
            // a stick or D-pad that is still held. No release is required.
            if (unwinding && unwindTimer.seconds() >= unwindWaitSeconds) {
                unwinding = false;
                moveState = "Ready";
            }

            // Y returns to the zero established at INIT, even during an
            // unwind. The equivalent target was already sent at full speed;
            // manual input automatically resumes after the estimated wait.
            if (newY) {
                unwinding = false;
                moveState = "Ready";
                moveToDegrees(0.0);
                virtualDegrees = 0.0;
            } else if (unwinding) {
                // Servo is moving to its equivalent heading at full speed.
            } else if (newA && !gamepad1.b) {
                requestFullTurn(1);
            } else if (newB && !gamepad1.a) {
                requestFullTurn(-1);
            } else if (!gamepad1.a && !gamepad1.b
                    && !gamepad1.y) {
                // Manual input works immediately while held. A/B/Y take
                // priority throughout their press, so they cannot add motion.
                double speed = manualSpeed(stickX);
                if (speed != 0.0) {
                    requestManualMove(speed * seconds);
                }
            }

            telemetry.addData("Physical target offset", "%.1f deg",
                    commandedDegrees);
            telemetry.addData("Virtual offset", "%.1f deg", virtualDegrees);
            telemetry.addData("Move state", moveState);
            telemetry.addData("Resume in", "%.1f sec", unwinding
                    ? Math.max(0.0, unwindWaitSeconds - unwindTimer.seconds())
                    : 0.0);
            telemetry.addData("Right stick X", "%.2f", stickX);
            telemetry.addData("Servo position", "%.4f",
                    HOME_POSITION + commandedDegrees * SERVO_TO_TURRET_RATIO
                            / SERVO_TRAVEL_DEGREES);
            telemetry.addData("Travel limit", travelLimitReached
                    ? "Reached; move the other way" : "OK");
            telemetry.update();
            sleep(10);
        }
    }

    private double manualSpeed(double stickX) {
        double speed = 0.0;
        if (gamepad1.dpad_right) speed += DPAD_SPEED_DEG_PER_SEC;
        if (gamepad1.dpad_left) speed -= DPAD_SPEED_DEG_PER_SEC;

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

    private void moveToDegrees(double degrees) {
        double limitedDegrees = Math.max(-MAX_TURRET_OFFSET_DEGREES,
                Math.min(MAX_TURRET_OFFSET_DEGREES, degrees));
        travelLimitReached = limitedDegrees != degrees;
        if (limitedDegrees != commandedDegrees) {
            commandedDegrees = limitedDegrees;
            commandBothServos();
        }
    }

    private void requestManualMove(double deltaDegrees) {
        double nextDegrees = commandedDegrees + deltaDegrees;
        boolean needsUnwind = false;

        // Headings repeat every 360 degrees. +401 and +41 face the same way.
        // When a command crosses +400, send the servo backward one turn to
        // the equivalent angle. Do the opposite after crossing -400.
        while (nextDegrees > MAX_TURRET_OFFSET_DEGREES) {
            nextDegrees -= ONE_TURN_DEGREES;
            needsUnwind = true;
        }
        while (nextDegrees < -MAX_TURRET_OFFSET_DEGREES) {
            nextDegrees += ONE_TURN_DEGREES;
            needsUnwind = true;
        }

        virtualDegrees += deltaDegrees;
        if (needsUnwind) {
            beginUnwind(nextDegrees);
        } else {
            moveToDegrees(nextDegrees);
        }
    }

    private void requestFullTurn(int direction) {
        double nextDegrees = commandedDegrees
                + direction * ONE_TURN_DEGREES;
        boolean needsUnwind = nextDegrees > MAX_TURRET_OFFSET_DEGREES
                || nextDegrees < -MAX_TURRET_OFFSET_DEGREES;
        if (needsUnwind) {
            // A full turn backward ends at the same heading as a full turn
            // forward. Choose the direction that stays within the limits.
            nextDegrees = commandedDegrees - direction * ONE_TURN_DEGREES;
        }

        virtualDegrees += direction * ONE_TURN_DEGREES;
        if (needsUnwind) {
            beginUnwind(nextDegrees);
        } else {
            moveToDegrees(nextDegrees);
        }
    }

    private void beginUnwind(double equivalentDegrees) {
        double distance = Math.abs(equivalentDegrees - commandedDegrees);
        moveToDegrees(equivalentDegrees); // One command: move as fast as possible.
        unwinding = distance > 0.0;
        unwindWaitSeconds = distance / ESTIMATED_UNWIND_SPEED_DEG_PER_SEC
                + UNWIND_WAIT_MARGIN_SECONDS;
        moveState = unwinding ? "Unwinding at full speed" : "Ready";
        unwindTimer.reset();
    }

    private void commandBothServos() {
        // The same logical angle goes to both servos. turret2's direction
        // setting above handles a mirrored mounting if needed.
        double position = HOME_POSITION + commandedDegrees
                * SERVO_TO_TURRET_RATIO / SERVO_TRAVEL_DEGREES;
        turret1.setPosition(position);
        turret2.setPosition(position);
    }
}
