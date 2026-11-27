package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Displays robot position relative to where this OpMode starts.
 *
 * X and Y are in millimeters. Theta (heading) is in degrees.
 * The code reads two goBILDA 4-Bar pods through a Pinpoint V2; it does not
 * drive the robot or control the shooter, turret, or hood.
 */
@TeleOp(name = "Pinpoint Relative Pose", group = "Sensor")
public class PinpointRelativePose extends LinearOpMode {

    // This must exactly match the Pinpoint's name in the robot configuration.
    private static final String PINPOINT_NAME = "pinpoint";

    // Distances from the center of the robot to the CENTER OF EACH POD WHEEL.
    // X offset: sideways position of the forward-tracking (X) pod.
    //            Left of center is positive; right of center is negative.
    // Y offset: front/back position of the sideways-tracking (Y) pod.
    //            In front of center is positive; behind center is negative.
    // Java uses a period as the decimal separator, even if you write decimals
    // with a comma elsewhere. Both measurements below are in millimeters.
    private static final double X_POD_OFFSET_MM = -107.92732;
    private static final double Y_POD_OFFSET_MM = -34.73125;

    // Change either false to true if that pod counts in the wrong direction.
    // Correct X direction: the X reading increases when you push robot forward.
    // Correct Y direction: the Y reading increases when you push robot left.
    private static final boolean REVERSE_X_ENCODER = false;
    private static final boolean REVERSE_Y_ENCODER = false;

    @Override
    public void runOpMode() {
        // Look up the configured Pinpoint I2C device. This also verifies that
        // the name above matches the name in the Control Hub configuration.
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        // Tell the Pinpoint where the two pod wheels sit relative to the point
        // we want to track (here, the robot center). The unit is explicitly MM.
        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);

        // The driver already knows the encoder resolution for goBILDA 4-Bar
        // pods, so we do not need to enter wheel diameter or ticks per turn.
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // Turn the easy-to-edit booleans above into the driver's direction
        // settings. You can reverse one pod without changing the other.
        GoBildaPinpointDriver.EncoderDirection xDirection = REVERSE_X_ENCODER
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
        GoBildaPinpointDriver.EncoderDirection yDirection = REVERSE_Y_ENCODER
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
        pinpoint.setEncoderDirections(xDirection, yDirection);

        telemetry.addLine("Keep the robot still when you press START.");
        telemetry.addLine("START will make its current pose (0, 0, 0).");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Reset position and calibrate the Pinpoint's built-in IMU ONCE.
        // The robot must be stationary here. Repeating this inside the loop
        // would keep erasing the position we are trying to measure.
        pinpoint.resetPosAndIMU();

        while (opModeIsActive()) {
            // Fetch a fresh reading before calling getPosition(). Without
            // update(), the displayed position can remain stale.
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            // These getters select the DISPLAY units. The pose origin is the
            // robot's position when START was pressed. X is forward, Y is left,
            // and positive theta is a counterclockwise turn from that heading.
            double xMm = pose.getX(DistanceUnit.MM);
            double yMm = pose.getY(DistanceUnit.MM);
            double thetaDeg = pose.getHeading(AngleUnit.DEGREES);

            // This single line is the requested (x, y, theta) format on the
            // Driver Station. The extra status line helps with debugging.
            telemetry.addData("Relative pose (x, y, theta)",
                    "(%.2f mm, %.2f mm, %.2f deg)", xMm, yMm, thetaDeg);
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.update();
        }
    }
}
