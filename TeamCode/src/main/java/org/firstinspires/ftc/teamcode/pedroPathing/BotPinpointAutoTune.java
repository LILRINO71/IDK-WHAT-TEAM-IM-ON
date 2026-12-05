package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.io.FileWriter;

// the robot tunes the pinpoint by itself: drives forward, slides left, spins half a turn
// needs about 2 feet clear around it. results on screen and in /sdcard/FIRST/pinpoint_tune.txt
@TeleOp(name = "Bot Pinpoint Auto Tune", group = "1 Bot")
public class BotPinpointAutoTune extends LinearOpMode {

    public static double DRIVE_POWER = 0.4;
    // sliding sideways needs more power than driving forward
    public static double STRAFE_POWER = 0.6;
    public static double DRIVE_SECONDS = 1.0;
    public static double SPIN_POWER = 0.35;
    // lowest spin power, too low and it stalls before 180
    public static double SPIN_MIN = 0.2;

    private DcMotorEx fl, bl, fr, br;
    private final StringBuilder log = new StringBuilder();
    private String status = "";

    @Override
    public void runOpMode() throws InterruptedException {
        fl = hardwareMap.get(DcMotorEx.class, "FL");
        bl = hardwareMap.get(DcMotorEx.class, "BL");
        fr = hardwareMap.get(DcMotorEx.class, "FR");
        br = hardwareMap.get(DcMotorEx.class, "BR");
        fl.setDirection(BotTeleOp.dir(BotTeleOp.FL_REVERSE));
        bl.setDirection(BotTeleOp.dir(BotTeleOp.BL_REVERSE));
        fr.setDirection(BotTeleOp.dir(BotTeleOp.FR_REVERSE));
        br.setDirection(BotTeleOp.dir(BotTeleOp.BR_REVERSE));
        for (DcMotorEx m : new DcMotorEx[] {fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        PinpointLocalizer loc = localizer(false, false, 0, 0);
        telemetry.addLine("unplug the USB. put the robot on the floor with 2 feet clear all around");
        telemetry.addLine("press start and step back. it moves slowly by itself for about 10 seconds");
        telemetry.update();
        waitForStart();

        // 1. drive forward: x should go up, if not the forward pod is reversed
        status = "driving forward";
        loc.setPose(Pose.zero());
        if (!move(loc, DRIVE_POWER, DRIVE_POWER, DRIVE_POWER, DRIVE_POWER)) return;
        double x = loc.pose().x();
        boolean xRev = x < 0;
        note(String.format("forward: x moved %.1f in, x pod %s", x, xRev ? "REVERSED" : "FORWARD"));

        // 2. slide left: y should go up, if not the strafe pod is reversed
        status = "sliding left";
        loc.setPose(Pose.zero());
        if (!move(loc, -STRAFE_POWER, STRAFE_POWER, STRAFE_POWER, -STRAFE_POWER)) return;
        double y = loc.pose().y();
        boolean yRev = y < 0;
        note(String.format("left: y moved %.1f in, y pod %s", y, yRev ? "REVERSED" : "FORWARD"));
        // too small to trust the direction, stop instead of guessing
        if (Math.abs(x) < 1 || Math.abs(y) < 1) {
            note("STOPPED: it barely moved, so the pod directions are a guess. raise DRIVE_POWER / STRAFE_POWER");
            save();
            status = "stopped, plug the USB back in";
            while (opModeIsActive()) show(loc);
            return;
        }

        // 3. spin half a turn to the left with offsets at 0, how far the pinpoint drifts gives the offsets
        status = "spinning half a turn";
        loc = localizer(xRev, yRev, 0, 0);
        double turned = spin(loc);
        if (Double.isNaN(turned)) return;
        Pose end = loc.pose();
        note(String.format("spin: turned %.1f deg, pinpoint moved x %.2f y %.2f in", Math.toDegrees(turned), end.x(), end.y()));

        // solve for the pod point from how it moved: d = (R - I) r
        double c = Math.cos(turned), s = Math.sin(turned), det = 2 - 2 * c;
        double rx = ((c - 1) * end.x() + s * end.y()) / det;
        double ry = (-s * end.x() + (c - 1) * end.y()) / det;
        // same mapping as Pedro's tuner: xPodOffset from y, yPodOffset from x
        double xOff = ry, yOff = rx;
        if (Math.abs(Math.toDegrees(turned) - 180) > 20) note("WARNING: turn was far from 180, run it again");

        String code = String.format("xPodOffset %.3f, yPodOffset %.3f, xPodDirection %s, yPodDirection %s",
                xOff, yOff, xRev ? "REVERSED" : "FORWARD", yRev ? "REVERSED" : "FORWARD");
        note("RESULT " + code);
        save();

        // 4. check: spin again with the new offsets, the pinpoint should barely move
        status = "check spin with the new offsets";
        loc = localizer(xRev, yRev, xOff, yOff);
        double turned2 = spin(loc);
        if (Double.isNaN(turned2)) return;
        Pose check = loc.pose();
        double drift = Math.hypot(check.x(), check.y());
        note(String.format("check: turned %.1f deg, drifted %.2f in  %s", Math.toDegrees(turned2), drift,
                drift < 0.5 ? "GOOD" : drift < 1 ? "OK" : "BAD, run it again"));
        save();

        status = "done, plug the USB back in";
        while (opModeIsActive()) show(loc);
    }

    // spin about half a turn to the left. returns how far it turned, NaN if stopped
    private double spin(PinpointLocalizer loc) {
        loc.setPose(Pose.zero());
        loc.update();
        double turned = 0, last = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && turned < Math.PI && t.seconds() < 10) {
            loc.update();
            double h = loc.pose().heading();
            turned += wrap(h - last);
            last = h;
            // slow down near the end so it stops close to 180
            double p = Math.max(SPIN_MIN, SPIN_POWER * Math.min(1, (Math.PI - turned) / 0.6));
            drive(-p, -p, p, p);
            show(loc);
        }
        drive(0, 0, 0, 0);
        if (!settle(loc)) return Double.NaN;
        return turned + wrap(loc.pose().heading() - last);
    }

    private PinpointLocalizer localizer(boolean xRev, boolean yRev, double xOff, double yOff) {
        return new PinpointLocalizer(hardwareMap, new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodDirection.set(xRev ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(yRev ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.xPodOffset.set(xOff);
            c.yPodOffset.set(yOff);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        }));
    }

    // run the wheels for DRIVE_SECONDS, then stop and let the robot settle
    private boolean move(PinpointLocalizer loc, double pfl, double pbl, double pfr, double pbr) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < DRIVE_SECONDS) {
            drive(pfl, pbl, pfr, pbr);
            loc.update();
            show(loc);
        }
        drive(0, 0, 0, 0);
        return settle(loc);
    }

    private boolean settle(PinpointLocalizer loc) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < 0.7) {
            if (!opModeIsActive()) return false;
            loc.update();
            show(loc);
        }
        return true;
    }

    private void drive(double pfl, double pbl, double pfr, double pbr) {
        fl.setPower(pfl);
        bl.setPower(pbl);
        fr.setPower(pfr);
        br.setPower(pbr);
    }

    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private void show(PinpointLocalizer loc) {
        Pose p = loc.pose();
        telemetry.addData("doing", status);
        telemetry.addData("pinpoint", "x %.1f  y %.1f  heading %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine(log.toString());
        telemetry.update();
    }

    private void note(String s) {
        log.append(s).append('\n');
        RobotLog.ii("PinpointTune", s);
    }

    private void save() {
        try (FileWriter w = new FileWriter("/sdcard/FIRST/pinpoint_tune.txt")) {
            w.write(log.toString());
        } catch (Exception e) {
            RobotLog.ee("PinpointTune", "could not save: " + e);
        }
    }
}
