package org.firstinspires.ftc.teamcode.teleop;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.TurretTracker;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Locale;

/**
 * Dedicated Turret-Only OpMode for testing, soft limit finding,
 * zeroing, and auto/manual tracking tuning without running the drivetrain or shooter.
 */
@Config
@TeleOp(name = "Tuning: Turret Only OpMode", group = "Tuning")
public class TurretOnlyOpMode extends LinearOpMode {

    private DcMotorEx turretMotor;
    private TurretTracker turretTracker;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // Alliance selection for cluster IDs
    public static boolean BLUE_ALLIANCE = true;

    // Manual vs Auto Tracking Toggle
    private boolean autoTracking = true;
    private boolean lastLeftBumper = false;
    private boolean lastXButton = false;

    private double lastTagSpacing = 40.0;
    private String lastDetectedCell = "NONE";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        turretTracker = new TurretTracker(hardwareMap);

        // Connect Pinpoint IMU if available
        try {
            GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
            turretTracker.setOdo(odo);
        } catch (Exception e1) {
            try {
                GoBildaPinpointDriver pin = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
                turretTracker.setPin(pin);
            } catch (Exception ignored) {}
        }

        initAprilTag();

        telemetry.addLine("=== TURRET-ONLY TUNING OPMODE ===");
        telemetry.addLine("Controls:");
        telemetry.addLine("  Left Bumper      : Toggle Auto-Tracking vs Manual Control");
        telemetry.addLine("  Button X         : Zero Motor Encoder (resets current position to 0)");
        telemetry.addLine("  Right Stick X    : Manual Jog Power (when auto-tracking is OFF)");
        telemetry.addLine("  D-pad Left/Right : Adjust Live Aim Offset (+/- 1 px)");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            double currentTicks = turretMotor.getCurrentPosition();
            double motorVelocity = turretMotor.getVelocity();

            // 1. Toggle Auto/Manual with Left Bumper
            boolean currentLeftBumper = gamepad1.left_bumper;
            if (currentLeftBumper && !lastLeftBumper) {
                autoTracking = !autoTracking;
            }
            lastLeftBumper = currentLeftBumper;

            // 2. Zero Encoder with Button X
            boolean currentX = gamepad1.x;
            if (currentX && !lastXButton) {
                turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            lastXButton = currentX;

            // 3. Live Aim Offset Adjustments (D-pad Left / Right)
            if (gamepad1.dpad_left) {
                turretTracker.adjustAimOffsetPixels(0.5);
            } else if (gamepad1.dpad_right) {
                turretTracker.adjustAimOffsetPixels(-0.5);
            }

            // 4. Vision Processing
            double pixelErrorX = calculateAprilTagPixelError();

            double appliedPower = 0.0;

            if (autoTracking) {
                // Auto Tracking via TurretTracker
                appliedPower = turretTracker.update(pixelErrorX, lastDetectedCell);
            } else {
                // Manual Jog via Right Stick X with physical soft limits
                double manualPower = -gamepad1.right_stick_x * 0.50;
                double effectiveTicks = currentTicks - turretTracker.getEncoderOffsetTicks();

                if (effectiveTicks >= TurretTracker.TURRET_LIMIT_TICKS && manualPower > 0) {
                    manualPower = 0.0;
                } else if (effectiveTicks <= -TurretTracker.TURRET_LIMIT_TICKS && manualPower < 0) {
                    manualPower = 0.0;
                }

                turretMotor.setPower(manualPower);
                appliedPower = manualPower;
            }

            // Telemetry & Dashboard Plotting
            telemetry.addLine("===== TURRET MONITOR =====");
            telemetry.addData("Mode", autoTracking ? "AUTOMATIC (Vision + IMU)" : "MANUAL (Right Stick)");
            telemetry.addData("Tracker State", turretTracker.getTrackerState());
            telemetry.addData("Turret Pos Ticks", "%.1f (Raw: %d)", turretTracker.getTurretPosition(), (int) currentTicks);
            telemetry.addData("Turret Angle Deg", "%.1f deg", turretTracker.getTurretPosition() / TurretTracker.TICKS_PER_DEGREE);
            telemetry.addData("Applied Power", "%.3f", appliedPower);
            telemetry.addData("Motor Velocity", "%.1f ticks/s", motorVelocity);

            telemetry.addLine("\n===== VISION & TARGET LOCK =====");
            telemetry.addData("Selected Cell", lastDetectedCell);
            telemetry.addData("Pixel Error X", pixelErrorX != -99999 ? String.format(Locale.US, "%.1f px", pixelErrorX) : "NO TAG");
            telemetry.addData("Filtered Pixel Error", "%.1f px", turretTracker.getFilteredPixelError());
            telemetry.addData("Turret Aim Offset", "%.1f px", turretTracker.getAimOffsetPixels());
            telemetry.addData("Target World Heading", "%.1f deg", turretTracker.getTargetTurretHeading());
            telemetry.addData("Bot Yaw Rate", "%.1f deg/s", turretTracker.getBotYawRateDegSec());

            FtcDashboard dashboard = FtcDashboard.getInstance();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Turret Pos Ticks", currentTicks);
            packet.put("Turret Angle Deg", currentTicks / TurretTracker.TICKS_PER_DEGREE);
            packet.put("Turret Power", appliedPower);
            packet.put("Pixel Error X", pixelErrorX);
            packet.put("Filtered Error X", turretTracker.getFilteredPixelError());
            dashboard.sendTelemetryPacket(packet);

            telemetry.update();
        }

        turretMotor.setPower(0);
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    private void initAprilTag() {
        try {
            aprilTag = new AprilTagProcessor.Builder()
                    .setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                    .setNumThreads(4)
                    .build();
            aprilTag.setDecimation(1.0f);

            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(640, 480))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .build();
        } catch (Exception ignored) {}
    }

    private double calculateAprilTagPixelError() {
        if (aprilTag == null) return -99999;
        List<AprilTagDetection> detections = aprilTag.getDetections();
        if (detections == null || detections.isEmpty()) return -99999;

        int audienceStart = BLUE_ALLIANCE ? 38 : 34;
        int scoringStart  = BLUE_ALLIANCE ? 42 : 30;

        int audienceCount = 0;
        int scoringCount = 0;

        for (AprilTagDetection detection : detections) {
            if (detection.id >= audienceStart && detection.id <= audienceStart + 3) {
                audienceCount++;
            } else if (detection.id >= scoringStart && detection.id <= scoringStart + 3) {
                scoringCount++;
            }
        }

        boolean audienceSide = audienceCount >= scoringCount;
        int targetClusterStart = audienceSide ? audienceStart : scoringStart;
        int count = audienceSide ? audienceCount : scoringCount;

        if (count == 0) return -99999;

        double sumX = 0;
        double sumIndex = 0;
        for (AprilTagDetection detection : detections) {
            int index = detection.id - targetClusterStart;
            if (index >= 0 && index <= 3) {
                sumX += detection.center.x;
                sumIndex += index;
            }
        }

        double sumSpacing = 0;
        int pairs = 0;
        for (AprilTagDetection a : detections) {
            int indexA = a.id - targetClusterStart;
            if (indexA < 0 || indexA > 3) continue;
            for (AprilTagDetection b : detections) {
                int indexB = b.id - targetClusterStart;
                if (indexB <= indexA || indexB > 3) continue;
                sumSpacing += (b.center.x - a.center.x) / (indexB - indexA);
                pairs++;
            }
        }

        if (pairs > 0) {
            lastTagSpacing = sumSpacing / pairs;
        }

        double avgIndex = sumIndex / count;
        double centreX = (sumX / count) + (1.5 - avgIndex) * lastTagSpacing;
        lastDetectedCell = audienceSide ? "AUDIENCE" : "SCORING";

        return 320.0 - centreX;
    }
}
