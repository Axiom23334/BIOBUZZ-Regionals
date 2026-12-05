
package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;

@Autonomous(name = "Pinpoint X Test")
public class Pinpointtest extends LinearOpMode {

    private GoBildaPinpointDriver odo;

    @Override
    public void runOpMode() {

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

        odo.resetPosAndIMU();

        telemetry.addLine("PINPOINT X TEST");
        telemetry.addLine("Robot must remain stationary initially");
        telemetry.addLine("A = Reset position");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        double previousX = 0;
        double startingX = 0;

        boolean firstUpdate = true;

        while (opModeIsActive()) {

            odo.update();

            double x = odo.getPosX();
            double y = odo.getPosY();

            double headingRad = odo.getHeading(AngleUnit.RADIANS);
            double headingDeg = odo.getHeading(AngleUnit.DEGREES);

            if (firstUpdate) {
                previousX = x;
                startingX = x;
                firstUpdate = false;
            }

            if (gamepad1.a) {
                odo.resetPosAndIMU();

                previousX = 0;
                startingX = 0;

                sleep(300);
                continue;
            }

            double deltaX = x - previousX;
            double totalX = x - startingX;
            FtcDashboard dashboard = FtcDashboard.getInstance();

            Telemetry dashboardTelemetry = dashboard.getTelemetry();
            dashboardTelemetry.addLine("========== PINPOINT ==========");

            dashboardTelemetry.addData("X (cm)", x);
            dashboardTelemetry.addData("Y (cm)", y);

            dashboardTelemetry.addLine("========== X DEBUG ==========");

            dashboardTelemetry.addData("Previous X", previousX);
            dashboardTelemetry.addData("Delta X", deltaX);
            dashboardTelemetry.addData("Total X Change", totalX);

            dashboardTelemetry.addLine("========== HEADING ==========");

            dashboardTelemetry.addData("Heading (degrees)", headingDeg);
            dashboardTelemetry.addData("Heading (radians)", headingRad);

            dashboardTelemetry.addLine("========== CONTROLS ==========");
            dashboardTelemetry.addData("A", "Reset position and IMU");

            dashboardTelemetry.update();


            previousX = x;

            sleep(20);
        }
    }
}
