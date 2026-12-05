package org.firstinspires.ftc.teamcode.teleop;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.maths.KalmanFilter;
import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;
import org.firstinspires.ftc.teamcode.subsystems.TurretTracker;
import org.firstinspires.ftc.teamcode.util.drivers.GoBildaPinpointDriver;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
// Remove Teleop tag to prevent accidental selection
// @TeleOp(name = "Nationals TeleOp", group = "Comp")
public class NationalsTeleop extends LinearOpMode {

    // Drive Motors (Diffy)
    private DcMotorEx frontRightMotor; // leftMotor1 in diffyCode
    private DcMotorEx backRightMotor;  // leftMotor2 in diffyCode
    private DcMotorEx frontLeftMotor;  // rightMotor1 in diffyCode
    private DcMotorEx backLeftMotor;   // rightMotor2 in diffyCode
    private static final boolean USE_WEBCAM = true;  // true for webcam, false for phone camera

    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    /**
     * The variable to store our instance of the vision portal.
     */
    private VisionPortal visionPortal;

    // Mechanism Motors & Servos
    private DcMotorEx turretMotor;
    private DcMotorEx mainTransfer;
    private DcMotorEx stransferMotor;
    private DcMotorEx shooterMotor;
    private Servo pitch;

    private Servo gate;

    private TurretTracker turretTracker;

    // Diffy drive tuning & readiness
    public static double kP1 = 0.7;
    public static double kP2 = 0.7;
    private boolean diffy1Ready = false;
    private boolean diffy2Ready = false;

    /* [UNUSED] Flipper servo positions
    public static double FLIPPER_DOWN = 0.0;
    public static double FLIPPER_UP = 1.0; */

    // Shooter PID (target 3500 RPM)
    private final PIDFController shooterPid = new PIDFController(0.0014, 0, 0, 0.00026);
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    public static double TARGET_SHOOTER_RPM = 2450;

    // State Machine States

    public enum RobotState {
        INTAKING,
        IDLE,
        SHOOTING
    }
    long lastLoopTime = 0;
    private RobotState currentState = RobotState.INTAKING;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private static final double SHOOT_DURATION_SECONDS = 1.0;

    // Button edge detection for bumper cycling and flipper
    private boolean lastR1 = false;
    private boolean lastL1 = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadUp = false;

    // Bumper state tracking for two-stage gate & feed control
    // Stage 0: Neutral (gate 0.5)
    // Stage 1: Primed (gate at 0 or 1, haptic pulse sent)
    // Stage 2: Second push & hold (holds gate, runs motor)
    private int leftBumperStage = 0;
    private int rightBumperStage = 0;

    protected boolean isBlueAlliance = true;

    public void setAlliance(boolean isBlue) {
        this.isBlueAlliance = isBlue;
    }

    private double lastTagSpacing = 40;
    private String lastDetectedCell = "NONE";

    // Kalman filter parameters on sensor input (raw AprilTag pixel Y measurement)
    public static double KALMAN_SENSOR_Q = 0.08; // Process noise (responsiveness to true robot motion)
    public static double KALMAN_SENSOR_R = 12.0; // Measurement noise (rejection of optical sensor noise)
    private final KalmanFilter sensorKalmanFilterY = new KalmanFilter(KALMAN_SENSOR_Q, KALMAN_SENSOR_R);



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




        initAprilTag();

        // Wait for the DS start button to be touched.
        telemetry.addData("DS preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch START to start OpMode");
        telemetry.update();

        // Initialize Drive Motors
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "backRightMotor");
        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "backLeftMotor");

        // Initialize Mechanism Hardware
        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        mainTransfer = hardwareMap.get(DcMotorEx.class, "mainTransfer");
        stransferMotor = hardwareMap.get(DcMotorEx.class, "stransferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        gate = hardwareMap.get(Servo.class, "gate");

        pitch = hardwareMap.get(Servo.class, "pitch");

        // Initialize Turret Tracker
        turretTracker = new TurretTracker(hardwareMap);
        if (odo != null) {
            turretTracker.setOdo(odo);
        }



        telemetry.addLine("Initialized. Waiting for start...");
        telemetry.update();
        double angle = 0;
        double override = 0;

        waitForStart();
        if (isStopRequested()) return;

        stateTimer.reset();

        while (opModeIsActive()) {
            double pixelErrorX = telemetryAprilTag(0);
            double pixelY = telemetryAprilTag(1);

            // Update Turret Tracker with vision error & Pinpoint heading
            double turretPower = turretTracker.update(pixelErrorX, lastDetectedCell);

            FtcDashboard dashboard = FtcDashboard.getInstance();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("x", pixelErrorX);
            packet.put("y", pixelY);
            packet.put("pos", turretTracker.getTurretPosition());
            packet.put("turretPower", turretPower);
            packet.put("trackerState", turretTracker.getTrackerState());
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Turret Pos", "%.0f", turretTracker.getTurretPosition());
            telemetry.addData("Turret Mode", turretTracker.getTrackerState());
            telemetry.addData("Shooter RPM", TARGET_SHOOTER_RPM);

            if (gamepad1.a){
                angle = angle + 0.001;
            } else if (gamepad1.y){
                angle = angle - 0.001;
            }
            if (gamepad1.start){
                override = 1;
            } else if (gamepad1.back){
                override = 0;
            }
            if (pixelErrorX != -99999) {
                // 1. Pass raw sensor Y into the Kalman filter first
                sensorKalmanFilterY.setParameters(KALMAN_SENSOR_Q, KALMAN_SENSOR_R);
                double filteredY = sensorKalmanFilterY.update(pixelY);

                // 2. Use the filtered sensor measurement to compute the regression
                if (override == 0) {
                    angle = -1*(0.00001) * filteredY * filteredY + 0.0022*filteredY-0.0363;
                }

                angle = Range.clip(angle, 0, 0.418);

                telemetry.addData("raw Y", "%.1f", pixelY);
                telemetry.addData("filtered Y", "%.1f", filteredY);
            } else {
                sensorKalmanFilterY.reset();
            }
            angle = Range.clip(angle, 0, 0.418);
            telemetry.addData("override", "%.1f", override);
            telemetry.addData("angle", angle);
            telemetry.addData("x", pixelErrorX);
            pitch.setPosition(angle);

            // =========================================================================
            // DUAL-SIDE INTAKE, GATE & TWO-STAGE BUMPER FEED CONTROL
            // Left Side: stransferMotor (Secondary transfer) -> Gate Pos 0
            // Right Side: mainTransfer (Main transfer)       -> Gate Pos 1
            // Neutral:                                       -> Gate Pos 0.5
            // =========================================================================
            boolean leftTriggerPressed = gamepad1.right_trigger > 0.2 || gamepad1.right_trigger_pressed;
            boolean rightTriggerPressed = gamepad1.left_trigger > 0.2 || gamepad1.left_trigger_pressed;

            boolean currentLeftBumper = gamepad1.right_bumper;
            boolean currentRightBumper = gamepad1.left_bumper;

            double mainPower = 0.0;
            double stransferPower = 0.0;
            double gateTargetPos = 0.5;

            // --- 1. LEFT BUMPER STATE MACHINE (Secondary side: stransferMotor & Gate 0) ---
            if (currentLeftBumper && !lastL1) {
                if (leftBumperStage == 0) {
                    // First press: move gate to pos 0 & 1-pulse haptic feedback
                    leftBumperStage = 1;
                    rightBumperStage = 0;
                    gamepad1.rumbleBlips(1);
                } else if (leftBumperStage == 1) {
                    // Second press: begin holding gate at 0 and running motor
                    leftBumperStage = 2;
                    gamepad1.rumbleBlips(2);
                }
            } else if (!currentLeftBumper && lastL1) {
                if (leftBumperStage == 2) {
                    // Released after second hold: return gate to 0.5 and stop motor
                    leftBumperStage = 0;
                    gamepad1.stopRumble();
                }
            }

            // --- 2. RIGHT BUMPER STATE MACHINE (Main side: mainTransfer & Gate 1) ---
            if (currentRightBumper && !lastR1) {
                if (rightBumperStage == 0) {
                    // First press: move gate to pos 1 & 1-pulse haptic feedback
                    rightBumperStage = 1;
                    leftBumperStage = 0;
                    gamepad1.rumbleBlips(1);
                } else if (rightBumperStage == 1) {
                    // Second press: begin holding gate at 1 and running motor
                    rightBumperStage = 2;
                    gamepad1.rumbleBlips(2);
                }
            } else if (!currentRightBumper && lastR1) {
                if (rightBumperStage == 2) {
                    // Released after second hold: return gate to 0.5 and stop motor
                    rightBumperStage = 0;
                    gamepad1.stopRumble();
                }
            }

            // --- 3. EXECUTE GATE POSITION & MOTOR POWERS ---
            if (leftTriggerPressed) {
                // Left trigger: intake secondary side (stransfer) and move gate to 0.5
                stransferPower = 1.0;
                gateTargetPos = 0.5;
                leftBumperStage = 0;
            } else if (rightTriggerPressed) {
                // Right trigger: intake main side (mainTransfer) and move gate to 0.5
                mainPower = 1.0;
                gateTargetPos = 0.5;
                rightBumperStage = 0;
            } else if (currentLeftBumper && leftBumperStage == 2) {
                // Second press and hold: hold gate at 0 and run stransferMotor continuously
                stransferPower = 1.0;
                mainPower = 1.0;
                gateTargetPos = 0.0;
            } else if (leftBumperStage == 1) {
                // First press: held at pos 0 awaiting second press
                mainPower = 0;
                gateTargetPos = 0.0;
            } else if (currentRightBumper && rightBumperStage == 2) {
                // Second press and hold: hold gate at 1 and run mainTransfer continuously
                mainPower = 1.0;
                gateTargetPos = 1.0;
            } else if (rightBumperStage == 1) {
                // First press: held at pos 1 awaiting second press
                mainPower = 0;
                gateTargetPos = 1.0;
            } else {
                gateTargetPos = 0.5;
            }

            // Manual gate override buttons if needed

            if (gamepad1.x){
                stransferPower = -1;
                mainPower = -1;
                gateTargetPos = 0.0;
            }
            if (gamepad1.b){
                stransferPower = -1;
                mainPower = -1;
                gateTargetPos = 0.5;
            }
            gate.setPosition(gateTargetPos);
            mainTransfer.setPower(mainPower);
            stransferMotor.setPower(stransferPower);

            lastL1 = currentLeftBumper;
            lastR1 = currentRightBumper;



            // 1. Inputs
            double driveScale = SwerveTeleOpConfig.DRIVE_SPEED_SCALAR;
            double rotScale = SwerveTeleOpConfig.ROTATION_SPEED_SCALAR;

            double strafe = -gamepad1.left_stick_x * driveScale;
            double forward = -gamepad1.left_stick_y * driveScale;


            double rot = gamepad1.right_stick_x * rotScale;

            // 2. Drive Command
            // We pass ALL config values here so they update live!
            // We pass ALL config values here so they update live!
            swerve.drive(
                    strafe, forward, rot,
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

            if (gamepad1.dpad_down) {
                TARGET_SHOOTER_RPM = TARGET_SHOOTER_RPM - 100;
            }
            if (gamepad1.dpad_up) {
                TARGET_SHOOTER_RPM = TARGET_SHOOTER_RPM + 100;
            }
            if (gamepad1.dpad_left) {
                TARGET_SHOOTER_RPM = TARGET_SHOOTER_RPM - 50;
            }
            if (gamepad1.dpad_right) {
                TARGET_SHOOTER_RPM = TARGET_SHOOTER_RPM + 50;
            }

            // ------------------- 4. MECHANISM CONTROL & STATE MACHINE -------------------
            // Continuous shooter PID targeting 3500 RPM
            double currentTicksPerSec = shooterMotor.getVelocity();
            double currentRPM = (-currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;
            shooterPid.setSetPoint(TARGET_SHOOTER_RPM);
            double shooterPower = shooterPid.calculate(currentRPM);
            shooterMotor.setPower(shooterPower);
            //telemetry.addData("Shooter RPM", "%.0f / %.0f", currentRPM, TARGET_SHOOTER_RPM);
            telemetry.addData("angle", angle);
            currentTicksPerSec = shooterMotor.getVelocity();
            currentRPM = (-currentTicksPerSec * 60.0) / SHOOTER_TICKS_PER_REV;
            telemetry.addData("Shooter RPM", "%.0f / %.0f", currentRPM, TARGET_SHOOTER_RPM);
            telemetry.update();


        }
        telemetry.addData("Shooter RPM", "%.0f / %.0f", TARGET_SHOOTER_RPM);

        // Clean up on stop
        frontRightMotor.setPower(0);
        backRightMotor.setPower(0);
        frontLeftMotor.setPower(0);
        backLeftMotor.setPower(0);
        stransferMotor.setPower(0);
        mainTransfer.setPower(0);
        shooterMotor.setPower(0);
        if (turretTracker != null) turretTracker.stop();
        else turretMotor.setPower(0);
    }
    private void initAprilTag() {
        // Create AprilTag processor configured with ThriftyCam / ThriftestCam lens intrinsics
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(578.272, 578.272, 402.145, 221.506) // ThriftyCam 640x480 calibration
                .setNumThreads(4)                                      // Parallel processing for fast detection
                .build();


        aprilTag.setDecimation(1.0f);

        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        // 640x480 resolution matches ThriftyCam intrinsics
        builder.setCameraResolution(new Size(640, 480));

        // StreamFormat.MJPEG eliminates USB 2.0 YUY2 bandwidth bottlenecks and unlocks 60+ FPS
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }

    private double telemetryAprilTag(int num) {
        double returnValue = -99999;
        if (visionPortal != null) {
            //telemetry.addData("VisionPortal FPS", "%.1f", visionPortal.getFps());
        }

        if (aprilTag != null) {

            List<AprilTagDetection> detections = aprilTag.getDetections();

            // AprilTag ID ranges:
            // BLUE AUDIENCE: 38-39-40-41 (start 38) | BLUE SCORING: 42-43-44-45 (start 42)
            // RED SCORING:   30-31-32-33 (start 30) | RED AUDIENCE: 34-35-36-37 (start 34)
            int audienceStart = isBlueAlliance ? 38 : 34;
            int scoringStart  = isBlueAlliance ? 42 : 30;

            int audienceCount = 0;
            int scoringCount = 0;

            // Count tags belonging to each CELL
            for (AprilTagDetection detection : detections) {

                if (detection.id >= audienceStart &&
                        detection.id <= audienceStart + 3) {

                    audienceCount++;

                } else if (detection.id >= scoringStart &&
                        detection.id <= scoringStart + 3) {

                    scoringCount++;
                }
            }

            // Automatically select the more likely CELL
            boolean audienceSide = audienceCount >= scoringCount;

            int targetClusterStart = audienceSide
                    ? audienceStart : scoringStart;

            int count = audienceSide ? audienceCount : scoringCount;

            FtcDashboard dashboard = FtcDashboard.getInstance();
            TelemetryPacket packet = new TelemetryPacket();

            if (count > 0) {

                double sumX = 0;
                double sumY = 0;
                double sumIndex = 0;

                // Calculate the centre using only the selected cluster
                for (AprilTagDetection detection : detections) {

                    int index = detection.id - targetClusterStart;

                    if (index >= 0 && index <= 3) {

                        sumX += detection.center.x;
                        sumY += detection.center.y;
                        sumIndex += index;
                    }
                }

                // Calculate spacing between visible tags
                double sumSpacing = 0;
                int pairs = 0;

                for (AprilTagDetection a : detections) {

                    int indexA = a.id - targetClusterStart;

                    if (indexA < 0 || indexA > 3) continue;

                    for (AprilTagDetection b : detections) {

                        int indexB = b.id - targetClusterStart;

                        if (indexB <= indexA || indexB > 3) continue;

                        sumSpacing += (b.center.x - a.center.x)
                                / (indexB - indexA);

                        pairs++;
                    }
                }

                // Update spacing when multiple tags are visible
                if (pairs > 0) {
                    lastTagSpacing = sumSpacing / pairs;
                }

                // Estimate centre of the complete four-tag row
                double averageIndex = sumIndex / count;

                double centreX = (sumX / count)
                        + (1.5 - averageIndex) * lastTagSpacing;

                double centreY = sumY / count;
                lastDetectedCell = audienceSide ? "AUDIENCE" : "SCORING";

                /*telemetry.addData("Alliance",
                        BLUE_ALLIANCE ? "BLUE" : "RED");

                telemetry.addData("Selected CELL",
                        audienceSide ? "AUDIENCE" : "FAR");

                telemetry.addData("Audience Tags", audienceCount);
                telemetry.addData("Far Tags", farCount);

                telemetry.addData("Selected IDs",
                        targetClusterStart + "-" + (targetClusterStart + 3));

                telemetry.addData("Visible Tags", count);

                telemetry.addData("Centre X", centreX);
                telemetry.addData("Centre Y", centreY);

                telemetry.addData("Tag Spacing", lastTagSpacing);*/


                if (num==0){
                    returnValue = 320-centreX;
                } else if (num==1){
                    returnValue = centreY;
                }


            } else {

            }

            dashboard.sendTelemetryPacket(packet);
        }
        return returnValue;
    }
}
