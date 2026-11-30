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
 * Turret field lock: the turret keeps pointing in the same FIELD direction
 * while the robot turns.
 *
 * The Pinpoint gives (x, y, theta). Theta is the robot's heading. Because the
 * turret is mounted on the rotating robot, the servo angle must be the
 * opposite of the robot's heading change:
 *
 *     turret angle = locked field heading - robot heading - home offset
 *
 * The Pinpoint X/Y are also used by POINT LOCK mode, which aims the turret at
 * a fixed field coordinate instead of a fixed direction.
 *
 * LATENCY: the control loop, telemetry, and Pinpoint read have been separated
 * so the software side is only a few milliseconds. The unavoidable limits are
 * the 50 Hz servo PWM frame (0-20 ms) and the servo's own mechanics. The
 * TURRET_LATENCY_COMPENSATION_SEC term predicts the heading slightly ahead to
 * reduce that dynamic lag. Zero latency is not physically possible with PWM
 * position servos; the telemetry shows the measured loop rate and Pinpoint
 * read time so you can see the real numbers on the robot.
 *
 * Controls (gamepad1):
 *   Left stick        drive (if ENABLE_DRIVE is true)
 *   Right stick X     rotate the robot; the turret stays on its field heading
 *   D-pad left/right  trim the locked field heading
 *   A                 capture the current turret direction as the new lock
 *   Y                 toggle FIELD HEADING LOCK / POINT LOCK
 *   X                 turn the lock on/off (off = turret follows the robot)
 *   B                 clear the aim trim
 *
 * IMPORTANT: these are POSITION servos (goBILDA 5-turn, Servo mode), and the
 * hub cannot read their real angle. The commanded angle is open-loop. Keep the
 * mechanical setup the same as the other turret OpModes.
 */
@TeleOp(name = "Turret Field Lock", group = "TeleOp")
public class TurretFieldLock extends LinearOpMode {

    // ---------------------------------------------------------------------
    // Hardware names (must match the Driver Station robot configuration)
    // ---------------------------------------------------------------------
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String TURRET_1_NAME = "turret1";
    private static final String TURRET_2_NAME = "turret2";

    private static final String LEFT_UP_NAME = "leftup";       // front left
    private static final String RIGHT_UP_NAME = "rightup";     // front right
    private static final String LEFT_DOWN_NAME = "leftdown";   // rear left
    private static final String RIGHT_DOWN_NAME = "rightdown"; // rear right

    // ---------------------------------------------------------------------
    // Pinpoint odometry setup (same values as the other Pinpoint OpModes)
    // ---------------------------------------------------------------------
    // Distances from the robot center to the CENTER of each pod wheel.
    // X pod: left of center is positive, right is negative.
    // Y pod: in front of center is positive, behind is negative.
    private static final double X_POD_OFFSET_MM = -107.92732;
    private static final double Y_POD_OFFSET_MM = -34.73125;

    // Reverse a pod if its reading counts the wrong way.
    private static final boolean REVERSE_X_ENCODER = false;
    private static final boolean REVERSE_Y_ENCODER = false;

    // ---------------------------------------------------------------------
    // Turret mechanics
    // ---------------------------------------------------------------------
    // Two goBILDA 5-turn position servos share the turret through 1.5:1 gears.
    // 1800 servo degrees over the full 500-2500 us PWM range.
    private static final double SERVO_TRAVEL_DEG = 1800.0;
    private static final double SERVO_DEG_PER_TURRET_DEG = 1.5;
    private static final double HOME_POSITION = 0.50;

    // Keep the turret inside +/-400 turret degrees. A full heading circle is
    // 360 degrees, so every field direction is still reachable.
    private static final double MAX_TURRET_DEG = 400.0;
    private static final double FULL_TURN_DEG = 360.0;

    // Change to -1.0 only if a positive servo command turns the turret the
    // wrong way (clockwise instead of counterclockwise). Test with the gears
    // disengaged first so the servos cannot fight each other.
    private static final double TURRET_SERVO_SIGN = 1.0;

    // Set true only if turret2 is mounted mirrored and must spin the opposite
    // way to help turret1.
    private static final boolean SERVO_2_REVERSED = false;

    // At servo position HOME_POSITION, which way does the barrel point
    // relative to robot forward? 0 = straight forward, +90 = left.
    private static final double TURRET_HOME_BARREL_ANGLE_DEG = 0.0;

    // The software slew limit is deliberately above the servo's real speed.
    // It only stops absurd jumps; it no longer adds lag during normal turns.
    private static final double MAX_TURRET_SLEW_DEG_PER_SEC = 1000.0;

    // Do not rewrite the servo for tiny changes. 0.1 degree keeps the static
    // error small without making the servo buzz.
    private static final double SERVO_UPDATE_DEADBAND_DEG = 0.10;

    // Command the heading a little ahead of the measured Pinpoint heading to
    // cancel part of the PWM and servo response delay. Tune 0.0 to 0.05 s.
    // 0.025 s is about one PWM frame plus the average software delay.
    private static final double TURRET_LATENCY_COMPENSATION_SEC = 0.025;

    // How fast D-pad left/right changes the locked field heading.
    private static final double AIM_TRIM_DEG_PER_SEC = 30.0;

    // The control loop runs as fast as the I2C read allows. Only the Driver
    // Station display is limited, so telemetry cannot slow the turret down.
    private static final double TELEMETRY_INTERVAL_SEC = 0.10;

    // Reject impossible heading-rate spikes from a delayed loop.
    private static final double MAX_HEADING_RATE_DEG_PER_SEC = 1500.0;

    // ---------------------------------------------------------------------
    // POINT LOCK target, in millimeters from the START pose (0, 0, 0).
    // +X is straight ahead at START, +Y is to the robot's left at START.
    // Example (1000, 0) = 1 meter straight ahead of where the robot started.
    // ---------------------------------------------------------------------
    private static final double TARGET_X_MM = 1000.0;
    private static final double TARGET_Y_MM = 0.0;

    // Turret pivot position relative to robot center. Leave both at zero if
    // the turret sits on the robot's rotation center.
    private static final double TURRET_PIVOT_FORWARD_MM = 0.0;
    private static final double TURRET_PIVOT_LEFT_MM = 0.0;

    // Do not try to compute a bearing when the target is this close.
    private static final double MIN_TARGET_DISTANCE_MM = 20.0;

    // ---------------------------------------------------------------------
    // Optional drive. Set false to test the turret alone (push/rotate the
    // robot by hand); the drive motors are then not looked up at all.
    // ---------------------------------------------------------------------
    private static final boolean ENABLE_DRIVE = true;
    private static final double STICK_DEADBAND = 0.06;

    private static final boolean REVERSE_LEFT_UP_MOTOR = true;
    private static final boolean REVERSE_RIGHT_UP_MOTOR = false;
    private static final boolean REVERSE_LEFT_DOWN_MOTOR = true;
    private static final boolean REVERSE_RIGHT_DOWN_MOTOR = false;

    // ---------------------------------------------------------------------
    // Hardware and state
    // ---------------------------------------------------------------------
    private DcMotor leftUp;
    private DcMotor rightUp;
    private DcMotor leftDown;
    private DcMotor rightDown;
    private ServoImplEx turret1;
    private ServoImplEx turret2;

    // Last angle sent to the servos, relative to the robot (0 = home).
    private double commandedTurretDeg = 0.0;

    // Angle we want after selecting the nearest equivalent +/-360 turn.
    private double desiredTurretDeg = 0.0;

    // The field direction the barrel should keep in HEADING LOCK mode.
    // This is captured at START and can be changed by the driver.
    private double lockWorldDeg = 0.0;

    // Field direction currently requested (heading lock or point lock).
    private double targetWorldDeg = 0.0;

    // Driver trim added to the locked direction, in degrees.
    private double aimTrimDeg = 0.0;

    // Remaining turret error after choosing the nearest reachable angle.
    private double aimErrorDeg = 0.0;

    // Robot turn rate, estimated from Pinpoint heading changes. This is used
    // for the latency prediction, not for the position command itself.
    private double headingRateDegPerSec = 0.0;
    private double lastHeadingDeg = 0.0;

    // Pinpoint linear velocity is used to predict the point-lock pivot a few
    // milliseconds ahead.
    private double robotVxMmPerSec = 0.0;
    private double robotVyMmPerSec = 0.0;

    // Diagnostics shown on the Driver Station.
    private double loopHz = 0.0;
    private double pinpointUpdateMs = 0.0;

    private boolean pointLock = false;
    private boolean lockEnabled = true;

    private boolean previousA = false;
    private boolean previousY = false;
    private boolean previousX = false;
    private boolean previousB = false;

    private String aimStatus = "WAITING FOR PINPOINT";

    @Override
    public void runOpMode() {
        turret1 = hardwareMap.get(ServoImplEx.class, TURRET_1_NAME);
        turret2 = hardwareMap.get(ServoImplEx.class, TURRET_2_NAME);

        if (ENABLE_DRIVE) {
            leftUp = hardwareMap.get(DcMotor.class, LEFT_UP_NAME);
            rightUp = hardwareMap.get(DcMotor.class, RIGHT_UP_NAME);
            leftDown = hardwareMap.get(DcMotor.class, LEFT_DOWN_NAME);
            rightDown = hardwareMap.get(DcMotor.class, RIGHT_DOWN_NAME);

            configureMotor(leftUp, REVERSE_LEFT_UP_MOTOR);
            configureMotor(rightUp, REVERSE_RIGHT_UP_MOTOR);
            configureMotor(leftDown, REVERSE_LEFT_DOWN_MOTOR);
            configureMotor(rightDown, REVERSE_RIGHT_DOWN_MOTOR);
        }

        // Full 5-turn PWM range. Both servos are position servos in mode S.
        PwmControl.PwmRange fullRange = new PwmControl.PwmRange(500, 2500);
        turret1.setPwmRange(fullRange);
        turret2.setPwmRange(fullRange);
        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(SERVO_2_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // Send the turret to its mechanical zero at INIT. Align the barrel at
        // the desired starting direction while the servos are at 0.50.
        commandTurret(0.0);

        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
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

        // Separate the display update rate from the control loop rate.
        telemetry.setMsTransmissionInterval(50);

        telemetry.addLine("Keep the robot still at START.");
        telemetry.addLine("The START position becomes (0, 0, 0).");
        telemetry.addLine("Y: point lock / heading lock");
        telemetry.addLine("A: capture current turret direction as lock");
        telemetry.addLine("X: turret lock on/off");
        telemetry.addLine("B: clear aim trim");
        telemetry.addLine("D-pad left/right: trim aim");
        if (ENABLE_DRIVE) {
            telemetry.addLine("Right stick X: rotate robot (turret stays fixed)");
        }
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Reset pose and wait for the Pinpoint to really be READY. A fixed
        // sleep could read a stale heading while the IMU is still calibrating.
        pinpoint.resetPosAndIMU();
        ElapsedTime readyTimer = new ElapsedTime();
        while (opModeIsActive() && readyTimer.seconds() < 1.0) {
            pinpoint.update();
            if (pinpoint.getDeviceStatus()
                    == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
            sleep(10);
        }
        pinpoint.update();

        double startHeadingDeg =
                pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        if (!Double.isFinite(startHeadingDeg)) startHeadingDeg = 0.0;

        // The turret starts at its home command, so its barrel direction is
        // the robot heading plus the mechanical home offset. That becomes the
        // first locked field direction.
        lastHeadingDeg = startHeadingDeg;
        lockWorldDeg = startHeadingDeg + TURRET_HOME_BARREL_ANGLE_DEG;
        aimTrimDeg = 0.0;

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime telemetryTimer = new ElapsedTime();
        // Start timing at the first control loop, not at INIT.
        timer.reset();
        telemetryTimer.reset();

        try {
            while (opModeIsActive()) {
                double dt = timer.seconds();
                timer.reset();
                // Avoid a huge slew step after a long telemetry pause.
                double controlDt = Math.min(dt, 0.25);

                if (dt > 0.0001) {
                    double instantHz = 1.0 / dt;
                    loopHz = loopHz == 0.0 ? instantHz
                            : 0.9 * loopHz + 0.1 * instantHz;
                }

                // Read the buttons once per loop, before any early return.
                boolean newA = gamepad1.a && !previousA;
                boolean newY = gamepad1.y && !previousY;
                boolean newX = gamepad1.x && !previousX;
                boolean newB = gamepad1.b && !previousB;
                previousA = gamepad1.a;
                previousY = gamepad1.y;
                previousX = gamepad1.x;
                previousB = gamepad1.b;

                // Driver aim trim. D-pad RIGHT is clockwise in the Pinpoint
                // field frame, so it subtracts from the field heading.
                double trimDirection = 0.0;
                if (gamepad1.dpad_right) trimDirection -= 1.0;
                if (gamepad1.dpad_left) trimDirection += 1.0;
                aimTrimDeg += trimDirection * AIM_TRIM_DEG_PER_SEC
                        * controlDt;
                aimTrimDeg = clamp(aimTrimDeg, -180.0, 180.0);

                // These mode buttons do not need a valid pose, so handle them
                // even while the Pinpoint is calibrating or faulted.
                if (newY) {
                    pointLock = !pointLock;
                    aimTrimDeg = 0.0;
                }
                if (newX) {
                    lockEnabled = !lockEnabled;
                }
                if (newB) {
                    aimTrimDeg = 0.0;
                }

                long updateStartNs = System.nanoTime();
                pinpoint.update();
                double measuredUpdateMs =
                        (System.nanoTime() - updateStartNs) / 1_000_000.0;
                pinpointUpdateMs = pinpointUpdateMs == 0.0
                        ? measuredUpdateMs
                        : 0.9 * pinpointUpdateMs + 0.1 * measuredUpdateMs;

                GoBildaPinpointDriver.DeviceStatus status =
                        pinpoint.getDeviceStatus();
                Pose2D pose = pinpoint.getPosition();
                double xMm = pose.getX(DistanceUnit.MM);
                double yMm = pose.getY(DistanceUnit.MM);
                double headingDeg = pose.getHeading(AngleUnit.DEGREES);
                robotVxMmPerSec = pinpoint.getVelX(DistanceUnit.MM);
                robotVyMmPerSec = pinpoint.getVelY(DistanceUnit.MM);
                if (!Double.isFinite(robotVxMmPerSec)) robotVxMmPerSec = 0.0;
                if (!Double.isFinite(robotVyMmPerSec)) robotVyMmPerSec = 0.0;

                boolean poseReady = status
                        == GoBildaPinpointDriver.DeviceStatus.READY
                        && Double.isFinite(xMm)
                        && Double.isFinite(yMm)
                        && Double.isFinite(headingDeg);

                if (poseReady) {
                    // Estimate turn rate with a fast filter. The old 0.8/0.2
                    // filter was too slow for latency prediction, so this uses
                    // 0.6/0.4 and clamps impossible spikes.
                    double rawRate = wrapDegrees(headingDeg - lastHeadingDeg)
                            / Math.max(dt, 0.001);
                    rawRate = clamp(rawRate,
                            -MAX_HEADING_RATE_DEG_PER_SEC,
                            MAX_HEADING_RATE_DEG_PER_SEC);
                    headingRateDegPerSec = 0.6 * headingRateDegPerSec
                            + 0.4 * rawRate;
                    lastHeadingDeg = headingDeg;

                    if (newA) {
                        // Capture the direction the barrel is commanded to
                        // right now and use it as the new heading lock.
                        lockWorldDeg = headingDeg
                                + TURRET_HOME_BARREL_ANGLE_DEG
                                + commandedTurretDeg;
                        aimTrimDeg = 0.0;
                        pointLock = false;
                    }

                    if (lockEnabled) {
                        updateAim(xMm, yMm, headingDeg,
                                robotVxMmPerSec, robotVyMmPerSec, controlDt);
                    } else {
                        // The servo stays at its last relative angle, so the
                        // turret turns with the robot. This is the "lock off"
                        // comparison mode.
                        desiredTurretDeg = commandedTurretDeg;
                        aimErrorDeg = 0.0;
                        targetWorldDeg = wrapDegrees(headingDeg
                                + TURRET_HOME_BARREL_ANGLE_DEG
                                + commandedTurretDeg);
                        aimStatus = "LOCK OFF - TURRET FOLLOWS ROBOT";
                    }
                } else {
                    // Never chase a bad pose. Position servos hold their last
                    // command on their own.
                    aimStatus = "WAITING FOR VALID POSE";
                }

                if (ENABLE_DRIVE) {
                    double forward = deadband(-gamepad1.left_stick_y);
                    double right = deadband(gamepad1.left_stick_x);
                    double clockwise = deadband(gamepad1.right_stick_x);
                    setMecanumPower(forward, right, clockwise, 1.0);
                }

                // Only the Driver Station display is rate-limited. The turret
                // control above runs every loop.
                if (telemetryTimer.seconds() >= TELEMETRY_INTERVAL_SEC) {
                    telemetryTimer.reset();

                    telemetry.addData("Mode", !lockEnabled
                            ? "LOCK OFF (turret follows robot)"
                            : (pointLock ? "POINT LOCK (fixed x,y)"
                                    : "FIELD HEADING LOCK"));
                    telemetry.addData("Robot pose (x, y, theta)",
                            "(%.1f mm, %.1f mm, %.1f deg)",
                            xMm, yMm, headingDeg);
                    telemetry.addData("Robot turn rate", "%.1f deg/s",
                            headingRateDegPerSec);
                    telemetry.addData("Target field heading", "%.1f deg",
                            targetWorldDeg);
                    telemetry.addData("Aim trim", "%.1f deg", aimTrimDeg);
                    telemetry.addData("Turret desired / commanded",
                            "%.1f / %.1f deg",
                            desiredTurretDeg, commandedTurretDeg);
                    telemetry.addData("Aim error", "%.1f deg", aimErrorDeg);
                    telemetry.addData("Servo position (both)", "%.4f",
                            servoPositionFor(commandedTurretDeg));
                    telemetry.addData("Turret range", "+/-%.0f deg",
                            MAX_TURRET_DEG);
                    telemetry.addData("Aim status", aimStatus);
                    telemetry.addData("Pinpoint status", status);
                    telemetry.addData("Control loop / Pinpoint read",
                            "%.0f Hz / %.2f ms", loopHz, pinpointUpdateMs);
                    telemetry.addData("Code revision", "Field Lock 2");
                    telemetry.update();
                }
                sleep(1);
            }
        } finally {
            if (ENABLE_DRIVE) {
                setMecanumPower(0.0, 0.0, 0.0, 1.0);
            }
        }
    }

    /**
     * Computes the turret angle for the selected lock mode and sends it.
     *
     * The heading and position are predicted a few milliseconds ahead to
     * cancel part of the servo/PWM delay. Steady-state accuracy is unchanged;
     * only the lag during motion is reduced.
     */
    private void updateAim(double robotXmm, double robotYmm,
                           double robotHeadingDeg,
                           double vxMmPerSec, double vyMmPerSec,
                           double dt) {
        double predictedHeadingDeg = robotHeadingDeg
                + headingRateDegPerSec * TURRET_LATENCY_COMPENSATION_SEC;
        double predictedXmm = robotXmm
                + vxMmPerSec * TURRET_LATENCY_COMPENSATION_SEC;
        double predictedYmm = robotYmm
                + vyMmPerSec * TURRET_LATENCY_COMPENSATION_SEC;

        double desiredWorldDeg;

        if (pointLock) {
            // Rotate the turret pivot's fixed robot-relative offset into the
            // field frame. This is only important if the pivot is off-center.
            double headingRad = Math.toRadians(predictedHeadingDeg);
            double pivotXmm = predictedXmm
                    + Math.cos(headingRad) * TURRET_PIVOT_FORWARD_MM
                    - Math.sin(headingRad) * TURRET_PIVOT_LEFT_MM;
            double pivotYmm = predictedYmm
                    + Math.sin(headingRad) * TURRET_PIVOT_FORWARD_MM
                    + Math.cos(headingRad) * TURRET_PIVOT_LEFT_MM;

            double deltaXmm = TARGET_X_MM - pivotXmm;
            double deltaYmm = TARGET_Y_MM - pivotYmm;
            double targetDistanceMm = Math.hypot(deltaXmm, deltaYmm);

            if (targetDistanceMm < MIN_TARGET_DISTANCE_MM) {
                // atan2(0, 0) has no useful direction. Keep the current angle.
                desiredWorldDeg = predictedHeadingDeg
                        + TURRET_HOME_BARREL_ANGLE_DEG
                        + commandedTurretDeg;
                aimStatus = "TARGET TOO CLOSE - HOLDING";
            } else {
                desiredWorldDeg = Math.toDegrees(
                        Math.atan2(deltaYmm, deltaXmm)) + aimTrimDeg;
                aimStatus = "POINT LOCK";
            }
        } else {
            // HEADING LOCK: keep one absolute field direction. Pinpoint
            // heading is positive counterclockwise, so when the robot turns
            // left, the turret command turns right by the same amount.
            desiredWorldDeg = lockWorldDeg + aimTrimDeg;
            aimStatus = "FIELD HEADING LOCK";
        }

        targetWorldDeg = wrapDegrees(desiredWorldDeg);

        double targetTurretDeg = wrapDegrees(desiredWorldDeg
                - predictedHeadingDeg - TURRET_HOME_BARREL_ANGLE_DEG);
        desiredTurretDeg = targetTurretDeg;
        applyTurretTarget(targetTurretDeg, dt);
    }

    /**
     * Chooses the equivalent angle nearest the current command, then applies
     * a slew limit and the servo update deadband.
     */
    private void applyTurretTarget(double targetDeg, double dt) {
        double bestDeg = nearestReachableTurretAngle(targetDeg);
        if (!Double.isFinite(bestDeg)) {
            aimErrorDeg = 0.0;
            aimStatus = "NO ANGLE WITHIN TURRET LIMITS";
            return;
        }

        // IMPORTANT: do NOT wrap this difference. Near the +/-400 degree
        // limit the only reachable equivalent can be more than 180 degrees
        // away, and wrapping would command the wrong direction into the stop.
        aimErrorDeg = bestDeg - commandedTurretDeg;
        if (Math.abs(aimErrorDeg) < SERVO_UPDATE_DEADBAND_DEG) {
            return;
        }

        double maxStep = MAX_TURRET_SLEW_DEG_PER_SEC * dt;
        double step = clamp(aimErrorDeg, -maxStep, maxStep);
        commandTurret(commandedTurretDeg + step);

        // Show the error that is still left after this command.
        aimErrorDeg = bestDeg - commandedTurretDeg;

        // The turret has a finite range. If the robot spins more than about
        // 400 degrees in one direction, the turret must unwind. Tell the
        // driver instead of silently sweeping across the field.
        if (Math.abs(commandedTurretDeg) >= MAX_TURRET_DEG - 0.5) {
            aimStatus = "TURRET AT LIMIT - UNWINDING";
        }
    }

    /**
     * 30, 390 and -330 degrees all point the same way. Pick the one closest
     * to the last command so the turret never takes an unnecessary full turn.
     */
    private double nearestReachableTurretAngle(double wrappedDesiredDeg) {
        double bestDeg = Double.NaN;
        double leastTravel = Double.POSITIVE_INFINITY;
        for (int turns = -2; turns <= 2; turns++) {
            double candidate = wrappedDesiredDeg + turns * FULL_TURN_DEG;
            if (Math.abs(candidate) > MAX_TURRET_DEG) continue;
            double travel = Math.abs(candidate - commandedTurretDeg);
            if (travel < leastTravel) {
                leastTravel = travel;
                bestDeg = candidate;
            }
        }
        return bestDeg;
    }

    private void commandTurret(double turretDegrees) {
        commandedTurretDeg = clamp(turretDegrees,
                -MAX_TURRET_DEG, MAX_TURRET_DEG);
        double servoPosition = servoPositionFor(commandedTurretDeg);
        // Both servos get the same logical position. turret2's direction
        // setting above handles a mirrored mechanical installation.
        turret1.setPosition(servoPosition);
        turret2.setPosition(servoPosition);
    }

    private double servoPositionFor(double turretDegrees) {
        double clamped = clamp(turretDegrees,
                -MAX_TURRET_DEG, MAX_TURRET_DEG);
        // 1.5 servo degrees are needed for each turret degree.
        return HOME_POSITION + TURRET_SERVO_SIGN * clamped
                * SERVO_DEG_PER_TURRET_DEG / SERVO_TRAVEL_DEG;
    }

    private void configureMotor(DcMotor motor, boolean reverse) {
        motor.setDirection(reverse ? DcMotor.Direction.REVERSE
                : DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private double deadband(double stickValue) {
        return Math.abs(stickValue) < STICK_DEADBAND ? 0.0 : stickValue;
    }

    private double wrapDegrees(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }

    private double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private void setMecanumPower(double forward, double right,
                                 double clockwise, double limit) {
        double leftUpPower = forward + right + clockwise;
        double rightUpPower = forward - right - clockwise;
        double leftDownPower = forward - right + clockwise;
        double rightDownPower = forward + right - clockwise;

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
