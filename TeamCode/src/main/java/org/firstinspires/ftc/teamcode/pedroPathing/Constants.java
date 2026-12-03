package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // weigh the robot, then run the Pedro tuners for the rest
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(12.5);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftFrontMotorName("FL")
            .leftRearMotorName("BL")
            .rightFrontMotorName("FR")
            .rightRearMotorName("BR")
            // set these with Bot Device Test, they come from BotTeleOp
            .leftFrontMotorDirection(BotTeleOp.dir(BotTeleOp.FL_REVERSE))
            .leftRearMotorDirection(BotTeleOp.dir(BotTeleOp.BL_REVERSE))
            .rightFrontMotorDirection(BotTeleOp.dir(BotTeleOp.FR_REVERSE))
            .rightRearMotorDirection(BotTeleOp.dir(BotTeleOp.BR_REVERSE))
            .useBrakeModeInTeleOp(true);

    // inches from the robot center: forward pod, left of center is +. strafe pod, in front of center is +
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-0.15)
            .strafePodX(-1.57)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
