
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.acmerobotics.dashboard.FtcDashboard;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Vector;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.subsystems.SwerveDrive;
import org.firstinspires.ftc.teamcode.teleop.SwerveTeleOpConfig;

import java.util.Iterator;

public class DiffyPedroDrivetrain extends Drivetrain {

    private final SwerveDrive swerveDrive;
    private final HardwareMap hardwareMap;

    // Last commanded movement
    private double lastForward = 0;
    private double lastStrafe = 0;
    private double lastRotation = 0;

    // Values set by Pedro's velocity tuners
    private double forwardVelocity = 0;
    private double lateralVelocity = 0;

    public DiffyPedroDrivetrain(HardwareMap hardwareMap) {

        this.hardwareMap = hardwareMap;

        swerveDrive = new SwerveDrive(
                FtcDashboard.getInstance().getTelemetry(),
                hardwareMap
        );

        nominalVoltage = 12.0;
        maxPowerScaling = 1.0;
    }

    @Override
    public double[] calculateDrive(
            Vector correctivePower,
            Vector headingPower,
            Vector pathingPower,
            double robotHeading) {

        // Combine Pedro's translational vectors
        Vector translation = correctivePower.plus(pathingPower);

        // Field-relative components
        double fieldX = translation.getXComponent();
        double fieldY = translation.getYComponent();

        // Convert field-relative movement to robot-relative movement
        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);

        double forward = fieldX * cos + fieldY * sin;
        double strafe = -fieldX * sin + fieldY * cos;

        // Pedro heading vector magnitude represents rotation
        double rotation = -headingPower.getMagnitude();

        // Apply Pedro's maximum power scaling
        forward *= maxPowerScaling;
        strafe *= maxPowerScaling;
        rotation *= maxPowerScaling;

        return new double[] {
                forward,
                strafe,
                rotation
        };
    }

    @Override
    public void runDrive(double[] drivePowers) {

        if (drivePowers == null || drivePowers.length < 3) {
            breakFollowing();
            return;
        }

        lastForward = drivePowers[0];
        lastStrafe = drivePowers[1];
        lastRotation = drivePowers[2];

        // Stop all motors if Pedro requests no movement
        if (Math.abs(lastForward) < 0.001 &&
                Math.abs(lastStrafe) < 0.001 &&
                Math.abs(lastRotation) < 0.001) {

            swerveDrive.stopMotors();
            return;
        }

        swerveDrive.drive(
                lastStrafe,
                lastForward,
                lastRotation,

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

    @Override
    public void breakFollowing() {
        lastForward = 0;
        lastStrafe = 0;
        lastRotation = 0;

        swerveDrive.stopMotors();
    }

    @Override
    public void updateConstants() {
        // No additional drivetrain constants to update
    }

    @Override
    public void startTeleopDrive() {
        // Not used by this autonomous drivetrain adapter
    }

    @Override
    public void startTeleopDrive(boolean brakeMode) {
        // Not used by this autonomous drivetrain adapter
    }

    // Pedro forward velocity calibration
    @Override
    public double xVelocity() {
        return forwardVelocity;
    }

    @Override
    public void setXVelocity(double xMovement) {
        forwardVelocity = xMovement;
    }

    // Pedro lateral velocity calibration
    @Override
    public double yVelocity() {
        return lateralVelocity;
    }

    @Override
    public void setYVelocity(double yMovement) {
        lateralVelocity = yMovement;
    }

    @Override
    public double getVoltage() {

        Iterator<VoltageSensor> iterator =
                hardwareMap.voltageSensor.iterator();

        if (iterator.hasNext()) {
            return iterator.next().getVoltage();
        }

        return 12.0;
    }

    @Override
    public String debugString() {

        return "Diffy Pedro Drivetrain\n" +
                "Forward: " + lastForward + "\n" +
                "Strafe: " + lastStrafe + "\n" +
                "Rotation: " + lastRotation + "\n" +
                "Forward velocity: " + forwardVelocity + "\n" +
                "Lateral velocity: " + lateralVelocity;
    }
}
