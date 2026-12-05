package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;
import org.firstinspires.ftc.teamcode.teleop.SwerveTeleOpConfig;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;

@Config
@Autonomous(name = "Nationals 1 Tip Autonomous", group = "Comp")
public class Nationals1Tip extends LinearOpMode {

    // Mechanism Hardware
    private DcMotorEx mainTransfer;
    long lastLoopTime = 0;
    private DcMotorEx stransferMotor;
    private DcMotorEx shooterMotor;
    private Servo gate;
    private Servo pitch;

    // Shooter PID (matching NationalsTeleop tuning)
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    public static double TARGET_SHOOTER_RPM = 2350;
    public static double HOOD_PITCH_POSITION = 0; // Default launch angle for 1-tip

    public static double kP = 0.00481;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.00026;
    private final PIDFController shooterPid = new PIDFController(kP, kI, kD, kF);

    // Configurable Transfer Feed Duration
    public static double FEED_DURATION_SECONDS = 4;

    // Gate target position during auto
    public static double gatePos = 0;

    // Delay before execution (configurable on init via Dpad Left/Right or Dashboard)
    public static double START_DELAY_SECONDS = 0.0;
    public static double DELAY_STEP = 0.5;

    // Edge detectors for init loop Dpad controls
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

    @Override
    public void runOpMode() throws InterruptedException {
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

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize Hardware
        mainTransfer = hardwareMap.get(DcMotorEx.class, "mainTransfer");
        stransferMotor = hardwareMap.get(DcMotorEx.class, "stransferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        gate = hardwareMap.get(Servo.class, "gate");
        pitch = hardwareMap.get(Servo.class, "pitch");

        mainTransfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stransferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Keep gate at 0.5 and pitch initialized
        gate.setPosition(gatePos);
        pitch.setPosition(HOOD_PITCH_POSITION);

        // =========================================================================
        // INIT LOOP: ALLOW DRIVER TO CONFIGURE DELAY USING DPAD LEFT / RIGHT
        // =========================================================================
        while (!isStarted() && !isStopRequested()) {
            boolean dpadLeft = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean dpadRight = gamepad1.dpad_right || gamepad2.dpad_right;

            if (dpadRight && !lastDpadRight) {
                START_DELAY_SECONDS += DELAY_STEP;
            } else if (dpadLeft && !lastDpadLeft) {
                START_DELAY_SECONDS = Math.max(0.0, START_DELAY_SECONDS - DELAY_STEP);
            }

            lastDpadLeft = dpadLeft;
            lastDpadRight = dpadRight;

            telemetry.addLine("=== NATIONALS 1-TIP AUTONOMOUS ===");
            telemetry.addLine("Driver Controls during Init:");
            telemetry.addLine("  D-pad RIGHT : Increase Start Delay (+0.5s)");
            telemetry.addLine("  D-pad LEFT  : Decrease Start Delay (-0.5s)");
            telemetry.addData("Configured Start Delay", "%.1f seconds", START_DELAY_SECONDS);
            telemetry.addData("Target Shooter RPM", "%.0f RPM", TARGET_SHOOTER_RPM);
            telemetry.addData("Transfer Feed Time", "%.1f seconds", FEED_DURATION_SECONDS);
            telemetry.update();

            sleep(20);
        }

        if (isStopRequested()) return;

        // =========================================================================
        // 1. EXECUTE CONFIGURED START DELAY (IF ANY)
        // =========================================================================
        ElapsedTime timer = new ElapsedTime();
        if (START_DELAY_SECONDS > 0) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < START_DELAY_SECONDS) {
                // While waiting, we can start spinning up the flywheel so it is at full speed
                spinUpShooter();
                gate.setPosition(gatePos);
                telemetry.addData("Status", "Waiting Start Delay... (%.1f / %.1f s)", timer.seconds(), START_DELAY_SECONDS);
                telemetryShooter();
            }
        }

        // =========================================================================
        // 2. SPIN UP SHOOTER TO TARGET RPM
        // =========================================================================
        timer.reset();
        pitch.setPosition(HOOD_PITCH_POSITION);

        // Allow up to 2 seconds or until RPM is within 50 RPM of target
        while (opModeIsActive() && timer.seconds() < 2.0) {
            double currentRPM = spinUpShooter();
            telemetry.addData("Status", "Spinning up flywheel...");
            telemetryShooter();
            if (Math.abs(currentRPM - TARGET_SHOOTER_RPM) < 50.0 && timer.seconds() > 0.8) {
                break;
            }
        }

        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.6) {
            swerve.drive(
                    0, -0.8, 0,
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
        }

        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.1) {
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
        }

        // =========================================================================
        // 3. SET GATE TO POSITION 1 & RUN MAIN TRANSFER FOR 8 SECONDS
        // =========================================================================

        mainTransfer.setPower(1.0);
        stransferMotor.setPower(1);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < FEED_DURATION_SECONDS) {
            spinUpShooter();
            gate.setPosition(gatePos);
            mainTransfer.setPower(1.0);
            stransferMotor.setPower(1);

            telemetry.addData("Status", "Shooting... (%.1f / %.1f s)", timer.seconds(), FEED_DURATION_SECONDS);
            telemetryShooter();
        }

        // =========================================================================
        // 4. STOP MECHANISMS & RETURN GATE TO NEUTRAL (0.5)
        // =========================================================================
        mainTransfer.setPower(0.0);
        stransferMotor.setPower(0.0);
        shooterMotor.setPower(0.0);
        gate.setPosition(gatePos);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.55) {
            swerve.drive(
                    0, 0, 0.8,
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
        }
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.1) {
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
        }
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 1.1) {
            swerve.drive(
                    0, -0.8, 0,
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
        }
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 5) {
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
        }

        telemetry.addData("Status", "Autonomous Complete. Stopped.");
        telemetry.update();
    }

    private double spinUpShooter() {
        shooterPid.setPIDF(kP, kI, kD, kF);
        shooterPid.setSetPoint(TARGET_SHOOTER_RPM);

        double currentTicksPerSec = shooterMotor.getVelocity();
        double currentRPM = (-currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;
        double shooterPower = shooterPid.calculate(currentRPM);
        shooterMotor.setPower(Range.clip(shooterPower, -1.0, 1.0));

        return currentRPM;
    }

    private void telemetryShooter() {
        double currentTicksPerSec = shooterMotor.getVelocity();
        double currentRPM = (-currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;

        telemetry.addData("Shooter RPM", "%.0f / %.0f", currentRPM, TARGET_SHOOTER_RPM);
        telemetry.addData("Gate Position", gate.getPosition());
        telemetry.update();

        FtcDashboard dashboard = FtcDashboard.getInstance();
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Shooter RPM", currentRPM);
        packet.put("Target RPM", TARGET_SHOOTER_RPM);
        packet.put("Gate Pos", gate.getPosition());
        dashboard.sendTelemetryPacket(packet);
    }
}
