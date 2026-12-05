package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.BotTeleOp;

// fill in with the AutoTune page: Pinpoint Tuner, then Foresight Tuner
public class Constants {

    // directions come from BotTeleOp, checked in Bot Device Test
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(BotTeleOp.dir(BotTeleOp.FL_REVERSE));
        c.frontRightDirection.set(BotTeleOp.dir(BotTeleOp.FR_REVERSE));
        c.backLeftDirection.set(BotTeleOp.dir(BotTeleOp.BL_REVERSE));
        c.backRightDirection.set(BotTeleOp.dir(BotTeleOp.BR_REVERSE));
    });

    // directions from Bot Pinpoint Auto Tune, offsets from CAD (strafe pod 1.7 in behind wheel center)
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.15);
        c.yPodOffset.set(-1.7);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // paste the Foresight Tuner result here. null until then, so auto won't run
    public static ForesightConfig foresightConfig = null;

    public static Drivetrain drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Algorithm algorithm() {
        return foresightConfig == null ? null : new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        if (foresightConfig == null)
            throw new IllegalStateException("run the Foresight Tuner and paste its result into Constants first");
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }
}
