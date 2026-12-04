
package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;
import org.firstinspires.ftc.teamcode.teleop.SwerveTeleOpConfig;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;

@Deprecated

@Disabled
@Autonomous(name = "Deprecatated: Swerve Auto", group = "DEPRECATED")
public class SUPERSIGMAAURAFULAUTO extends LinearOpMode {

    // ==================================
    // TUNING
    // Positions in centimetres
    // ==================================

    public static double X_KP = 0.07;
    public static double Y_KP = 0.07;
    public static double HEADING_KP = 2.5;

    public static double MAX_SPEED = 1;
    public static double MIN_SPEED = 0.25;
    public static double MAX_ROTATION = 0.5;

    public static double POSITION_TOLERANCE = 0.1;
    public static double HEADING_TOLERANCE = 2;

    // ==================================
    // HARDWARE
    // ==================================

    private SwerveDrive swerve;
    private GoBildaPinpointDriver odo;

    // ==================================
    // HELPERS
    // ==================================

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private void drive(double firstParameter,
                       double secondParameter,
                       double rotation) {

        swerve.drive(
                firstParameter,
                secondParameter,
                rotation,

                SwerveTeleOpConfig.module1Adjust,
                SwerveTeleOpConfig.module2Adjust,
                SwerveTeleOpConfig.module3Adjust,

                SwerveTeleOpConfig.Kp1,
                SwerveTeleOpConfig.Kd1,
                SwerveTeleOpConfig.Ki1,
                SwerveTeleOpConfig.Kf1,
                SwerveTeleOpConfig.Kl1,

                SwerveTeleOpConfig.Kp2,
                SwerveTeleOpConfig.Kd2,
                SwerveTeleOpConfig.Ki2,
                SwerveTeleOpConfig.Kf2,
                SwerveTeleOpConfig.Kl2,

                false,
                SwerveTeleOpConfig.IMU_POLARITY,
                SwerveTeleOpConfig.ROBOT_RADIUS
        );
    }

    // ==================================
    // GO TO POSITION
    // Absolute Pinpoint field coordinates
    // ==================================

    private void goTo(double targetX,
                      double targetY,
                      double targetHeading,
                      double power) {

        // Positive = anticlockwise
        // Negative = clockwise
        double targetHeadingRad = Math.toRadians(targetHeading);

        // ==================================
        // POSITION LOOP
        // ==================================

        while (opModeIsActive()) {

            odo.update();

            double x = odo.getPosX();
            double y = odo.getPosY();

            double heading = odo.getHeading(AngleUnit.RADIANS);

            // Absolute position errors
            double errorX = -targetX - x;
            double errorY = targetY - y;

            double distance = Math.hypot(errorX, errorY);

            // ==================================
            // PINPOINT FIELD COORDINATES
            // ==================================

            // Positive X = right
            // Negative X = left
            //
            // Negative Y = forward
            // Positive Y = backward

            double fieldRight = errorX;
            double fieldForward = -errorY;

            // ==================================
            // FIELD TO ROBOT TRANSFORMATION
            // ==================================

            double cos = Math.cos(heading);
            double sin = Math.sin(heading);

            double robotForward =
                    fieldForward * cos
                            + fieldRight * sin;

            double robotRight =
                    -fieldForward * sin
                            + fieldRight * cos;

            // ==================================
            // DIFFY INPUTS
            // ==================================

            // First parameter:
            // Positive = left
            // Negative = right

            // Second parameter:
            // Positive = forward
            // Negative = backward

            double firstParameter = 0;
            double secondParameter = 0;

            if (distance > POSITION_TOLERANCE) {

                double speed = clip(
                        distance * Math.max(X_KP, Y_KP),
                        MIN_SPEED,
                        MAX_SPEED
                );

                // LEFT / RIGHT
                firstParameter =
                        (robotForward / distance) * speed;

                // FORWARD / BACKWARD
                secondParameter =
                        -(robotRight / distance) * speed;
            }

            // ==================================
            // TELEMETRY
            // ==================================

            telemetry.addLine("========== POSITION DEBUG ==========");

            telemetry.addData("Target X", targetX);
            telemetry.addData("Target Y", targetY);
            telemetry.addData("Target Heading", targetHeading);

            telemetry.addLine("--- PINPOINT ---");
            telemetry.addData("X", x);
            telemetry.addData("Y", y);
            telemetry.addData("Heading (deg)", Math.toDegrees(heading));

            telemetry.addLine("--- FIELD ERRORS ---");
            telemetry.addData("Error X", errorX);
            telemetry.addData("Error Y", errorY);
            telemetry.addData("Distance", distance);

            telemetry.addLine("--- FIELD MOVEMENT ---");
            telemetry.addData("Field Forward", fieldForward);
            telemetry.addData("Field Right", fieldRight);

            telemetry.addLine("--- ROBOT MOVEMENT ---");
            telemetry.addData("Robot Forward", robotForward);
            telemetry.addData("Robot Right", robotRight);

            telemetry.addLine("--- DIFFY INPUTS ---");
            telemetry.addData("First (Left/Right)", firstParameter);
            telemetry.addData("Second (Forward/Back)", secondParameter);

            telemetry.addData("Actual First Input", firstParameter * power);
            telemetry.addData("Actual Second Input", secondParameter * power);

            telemetry.addData("Position Reached",
                    distance <= POSITION_TOLERANCE);

            telemetry.update();

            if (distance <= POSITION_TOLERANCE) {
                break;
            }

            drive(
                    Range.clip(firstParameter * power, -power, power),
                    Range.clip(secondParameter * power, -power, power),
                    0
            );
        }

        // ==================================
        // ROTATION LOOP
        // ==================================

        while (opModeIsActive()) {

            odo.update();

            double x = odo.getPosX();
            double y = odo.getPosY();

            double heading = odo.getHeading(AngleUnit.RADIANS);

            // Positive error = anticlockwise
            // Negative error = clockwise
            double headingError = angleWrap(
                    targetHeadingRad - heading
            );

            // Third parameter:
            // Positive = anticlockwise
            // Negative = clockwise
            double rotation = clip(
                    headingError * HEADING_KP,
                    -MAX_ROTATION,
                    MAX_ROTATION
            );

            if (Math.abs(Math.toDegrees(headingError))
                    < HEADING_TOLERANCE) {
                rotation = 0;
            }

            telemetry.addLine("========== ROTATION DEBUG ==========");

            telemetry.addData("Current X", x);
            telemetry.addData("Current Y", y);

            telemetry.addData("Current Heading (deg)",
                    Math.toDegrees(heading));

            telemetry.addData("Target Heading (deg)",
                    targetHeading);

            telemetry.addData("Heading Error (deg)",
                    Math.toDegrees(headingError));

            telemetry.addData("Rotation Command", rotation);

            telemetry.addData("Rotation Reached",
                    Math.abs(Math.toDegrees(headingError))
                            <= HEADING_TOLERANCE);

            telemetry.update();

            if (Math.abs(Math.toDegrees(headingError))
                    <= HEADING_TOLERANCE) {
                break;
            }

            drive(
                    0,
                    0,
                    Range.clip(rotation * power, -power, power)
            );
        }

        // ==================================
        // STOP
        // ==================================

        drive(0, 0, 0);
    }

    // ==================================
    // AUTONOMOUS
    // ==================================

    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        swerve = new SwerveDrive(telemetry, hardwareMap);

        odo = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "odo"
        );

        odo.setOffsets(75.5, 66.53);

        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        swerve.updateOdo(odo);

        odo.resetPosAndIMU();

        telemetry.addLine("SWERVE AUTO READY");
        telemetry.addLine("Positions in centimetres");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==================================
        // PATH
        // ==================================

        goTo(10, 0, 90, 0.8);

        goTo(10, 15, 90, 0.8);

        goTo(0, 15, -90, 0.8);

        goTo(10, 15, 0, 0.8);


        swerve.stopMotors();
    }
}
