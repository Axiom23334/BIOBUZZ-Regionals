
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    // Pedro follower tuning constants
    public static FollowerConstants followerConstants =
            new FollowerConstants();

    // Pinpoint configuration
    public static PinpointConstants pinpointConstants =
            new PinpointConstants()
                    .hardwareMapName("odo")
                    .forwardPodY(-7.7)
                    .strafePodX(7.5)
                    .distanceUnit(DistanceUnit.CM)
                    .encoderResolution(
                            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
                    )
                    .forwardEncoderDirection(
                            GoBildaPinpointDriver.EncoderDirection.FORWARD
                    )
                    .strafeEncoderDirection(
                            GoBildaPinpointDriver.EncoderDirection.FORWARD
                    );

    // Path constraints
    public static PathConstraints pathConstraints =
            new PathConstraints(0.99, 100, 1, 1);

    // Create Pedro follower
    // Create Pedro follower
    public static Follower createFollower(HardwareMap hardwareMap) {

        DiffyPedroDrivetrain drivetrain =
                new DiffyPedroDrivetrain(hardwareMap);

        // Forward velocity tuner result
        drivetrain.setXVelocity(78.71898116464689);
        drivetrain.setYVelocity(69.022469);

        return new FollowerBuilder(followerConstants, hardwareMap)
                .pinpointLocalizer(pinpointConstants)
                .pathConstraints(pathConstraints)
                .setDrivetrain(drivetrain)
                .build();
    }
}
