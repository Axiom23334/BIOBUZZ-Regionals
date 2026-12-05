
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

@Autonomous(name = "Deprecated: Swerve Auto", group = "DEPRECATED")
public class SUPERSIGMAAURAFULAUTO extends LinearOpMode {

    // ==================================
    // TUNING
    // ==================================

    public static double X_KP = 0.07;
    public static double HEADING_KP = 2.5;

    public static double MAX_SPEED = 1;
    public static double MIN_SPEED = 0.25;
    public static double MAX_ROTATION = 0.5;

    public static double POSITION_TOLERANCE = 0.1;
    public static double HEADING_TOLERANCE = 2;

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
    // GO TO RELATIVE DISTANCE
    //
    // Negative Pinpoint X = forward
    // Negative second parameter = forward
    // Y is completely ignored
    // ==================================

    private void goTo(double forwardDistance,
                      double targetHeading,
                      double power) {

        // Record starting position
        odo.update();

        double startingX = odo.getPosX();

        // Positive distance = forward
        // Negative distance = backward
        double targetX = startingX - forwardDistance;

        double targetHeadingRad = Math.toRadians(targetHeading);

        // ==================================
        // FORWARD / BACKWARD LOOP

        // ==================================
        // ROTATION LOOP
        // ==================================

        while (opModeIsActive()) {

            odo.update();

            double heading = odo.getHeading(AngleUnit.RADIANS);

            // Positive = anticlockwise
            // Negative = clockwise
            double headingError = angleWrap(
                    targetHeadingRad - heading
            );

            double rotation = clip(
                    headingError * HEADING_KP,
                    -MAX_ROTATION,
                    MAX_ROTATION
            );

            if (Math.abs(Math.toDegrees(headingError))
                    <= HEADING_TOLERANCE) {
                rotation = 0;
            }

            telemetry.addLine("========== ROTATION DEBUG ==========");

            telemetry.addData("Current Heading",
                    Math.toDegrees(heading));

            telemetry.addData("Target Heading", targetHeading);

            telemetry.addData("Heading Error",
                    Math.toDegrees(headingError));

            telemetry.addData("Rotation Command", rotation);

            telemetry.update();

            if (Math.abs(Math.toDegrees(headingError))
                    <= HEADING_TOLERANCE) {
                break;
            }

            drive(
                    0,
                    0,
                    Range.clip(
                            rotation * power,
                            -power,
                            power
                    )
            );
        }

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
        telemetry.addLine("Robot-centric movement");
        telemetry.addLine("X and heading only");
        telemetry.addLine("No strafing");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==================================
        // PATH
        //
        // goTo(distance in cm, heading in degrees, power)
        // ==================================

        goTo(0, 90, 0.8);

        goTo(0, 180, 0.8);

        swerve.stopMotors();
    }
}
