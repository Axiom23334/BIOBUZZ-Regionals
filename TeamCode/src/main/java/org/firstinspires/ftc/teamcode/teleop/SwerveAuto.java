package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;

@Autonomous(name = "FINAL AUTO", group = "Main")
public class SwerveAuto extends LinearOpMode {

    long lastLoopTime = 0;


    @Override
    public void runOpMode() {
        // Setup Telemetry (Phone + Dashboard)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Init Subsystems
        SwerveDrive swerve = new SwerveDrive(telemetry, hardwareMap);
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(-170.5, 42.023);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        swerve.updateOdo(odo);
        // Shooting Status



        telemetry.addData("Status", "Ready. Run 'Module Zeroing' if wheels are not aligned.");

        waitForStart();





        if (opModeIsActive()) {

            odo.update(GoBildaPinpointDriver.readData.ONLY_UPDATE_HEADING);

            // 1. Inputs
            double driveScale = SwerveTeleOpConfig.DRIVE_SPEED_SCALAR;
            double rotScale = SwerveTeleOpConfig.ROTATION_SPEED_SCALAR;

            // 2. Drive Command
            // We pass ALL config values here so they update live!
            swerve.drive(
                    0, 0.5, 0,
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
                    SwerveTeleOpConfig.FIELD_CENTRIC,
                    SwerveTeleOpConfig.IMU_POLARITY,
                    SwerveTeleOpConfig.ROBOT_RADIUS
            );

            sleep(1500);
            swerve.drive(
                    0, 0, 0,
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
                    SwerveTeleOpConfig.FIELD_CENTRIC,
                    SwerveTeleOpConfig.IMU_POLARITY,
                    SwerveTeleOpConfig.ROBOT_RADIUS
            );

            // 3. Reset IMU
            if (gamepad1.options || gamepad1.start) {
                swerve.resetIMU();
                gamepad1.rumble(500);
            }



            long currentTime = System.currentTimeMillis();
            long loopTime = currentTime - lastLoopTime;
            lastLoopTime = currentTime;






            // 4. Update Telemetry
            //telemetry.update();
        }
    }
}