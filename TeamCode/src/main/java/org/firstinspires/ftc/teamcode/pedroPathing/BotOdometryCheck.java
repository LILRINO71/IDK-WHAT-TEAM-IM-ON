package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.FileWriter;

// checks the pinpoint the same way Pedro's Foresight tuner reads it
// short moves: forward, left, turn. results on screen and in /sdcard/FIRST/odometry_check.txt
@TeleOp(name = "Bot Odometry Check", group = "1 Bot")
public class BotOdometryCheck extends LinearOpMode {

    public static double POWER = 0.4;
    public static double SECONDS = 0.7;

    private Localizer loc;
    private Drivetrain drive;
    private final StringBuilder log = new StringBuilder();
    private String status = "";

    @Override
    public void runOpMode() {
        loc = Constants.localizer(hardwareMap);
        drive = Constants.drivetrain(hardwareMap);
        telemetry.addLine("unplug the USB. robot on the mat, 2 feet clear in front and to the left");
        telemetry.addLine("press start and step back. three short moves");
        telemetry.update();
        waitForStart();

        Pose a = step("forward", new DrivePowers(POWER, 0, 0));
        if (a == null) return;
        Pose b = step("left", new DrivePowers(0, POWER, 0));
        if (b == null) return;
        Pose c = step("turn left", new DrivePowers(0, 0, POWER));
        if (c == null) return;

        note(String.format("forward: x %.1f  %s", a.x(), a.x() > 2 ? "GOOD" : a.x() < -2 ? "BACKWARDS" : "NOT MOVING"));
        note(String.format("left: y %.1f  %s", b.y(), b.y() > 2 ? "GOOD" : b.y() < -2 ? "BACKWARDS" : "NOT MOVING"));
        note(String.format("turn: heading %.0f deg  %s", Math.toDegrees(c.heading()),
                c.heading() > 0.1 ? "GOOD" : c.heading() < -0.1 ? "BACKWARDS" : "NOT MOVING"));
        save();
        status = "done, plug the USB back in";
        while (opModeIsActive()) show();
    }

    // one short move from zero, logs the pose every 0.1 s. null if stopped
    private Pose step(String name, DrivePowers power) {
        status = name;
        loc.setPose(Pose.zero());
        loc.update();
        ElapsedTime t = new ElapsedTime(), tick = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SECONDS) {
            drive.drive(power, true);
            loc.update();
            if (tick.seconds() > 0.1) {
                tick.reset();
                Pose p = loc.pose();
                log.append(String.format("  %s %.1fs  x %.2f y %.2f h %.1f%n", name, t.seconds(), p.x(), p.y(), Math.toDegrees(p.heading())));
            }
            show();
        }
        drive.stop();
        t.reset();
        while (t.seconds() < 0.7) {
            if (!opModeIsActive()) return null;
            loc.update();
            show();
        }
        return loc.pose();
    }

    private void show() {
        Pose p = loc.pose();
        telemetry.addData("doing", status);
        telemetry.addData("pinpoint", "x %.1f  y %.1f  heading %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }

    private void note(String s) {
        log.append(s).append('\n');
        RobotLog.ii("OdometryCheck", s);
        telemetry.addLine(s);
    }

    private void save() {
        try (FileWriter w = new FileWriter("/sdcard/FIRST/odometry_check.txt")) {
            w.write(log.toString());
        } catch (Exception e) {
            RobotLog.ee("OdometryCheck", "could not save: " + e);
        }
    }
}
