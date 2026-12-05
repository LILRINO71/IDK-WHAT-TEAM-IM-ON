package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.FileWriter;

// press start and step back: finds F and P for the flywheels by itself
// results go on the screen and in /sdcard/FIRST/flywheel_tune.txt
@TeleOp(name = "Bot Flywheel Auto Tune", group = "1 Bot")
public class BotFlywheelAutoTune extends LinearOpMode {

    // P values to try, the highest one that holds speed steady wins
    private static final double[] P_TRIES = {2, 5, 10, 15, 20, 30};

    private DcMotorEx o1, o2;
    private final StringBuilder log = new StringBuilder();
    private String status = "";

    @Override
    public void runOpMode() {
        o1 = hardwareMap.get(DcMotorEx.class, "outtake1");
        o2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        o1.setDirection(BotTeleOp.dir(BotTeleOp.OUTTAKE1_REVERSE));
        o2.setDirection(BotTeleOp.dir(BotTeleOp.OUTTAKE2_REVERSE));
        BotTeleOp.setupShooter(o1, o2);

        telemetry.addLine("charge the battery first. no balls in the shooter");
        telemetry.addLine("press start and keep hands clear, flywheels spin by themselves for about a minute");
        telemetry.update();
        waitForStart();

        double volts = battery();
        note(String.format("battery %.1f V, target %.0f rpm", volts, BotTeleOp.SHOOTER_RPM));

        // 1. full power to find top speed, F comes from that
        status = "measuring top speed";
        o1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        o2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        o1.setPower(1);
        o2.setPower(1);
        if (!pause(2500)) { stopAll(); return; }
        double sum = 0;
        int n = 0;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < 1000) {
            sum += tps();
            n++;
            show();
        }
        stopAll();
        if (!opModeIsActive() || n == 0) return;
        double top = sum / n;
        // no speed reading means the encoder cables are not plugged in
        if (rpm(top) < 300) {
            note(String.format("top speed only %.0f rpm. plug in the outtake encoder cables and run again", rpm(top)));
            save();
            while (opModeIsActive()) {
                telemetry.addLine(log.toString());
                telemetry.update();
            }
            return;
        }
        double f = 32767 / top;
        note(String.format("top speed %.0f rpm, F = %.2f", rpm(top), f));
        o1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        o2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (!spinDown()) return;

        // 2. try each P at the shooting speed
        double target = BotTeleOp.SHOOTER_RPM * BotTeleOp.TICKS_PER_REV / 60;
        double bestP = -1, fallbackP = P_TRIES[0], fallbackWobble = 1e9;
        for (double p : P_TRIES) {
            status = String.format("trying P = %.0f", p);
            o1.setVelocityPIDFCoefficients(p, 0, 0, f);
            o2.setVelocityPIDFCoefficients(p, 0, 0, f);
            double[] r = trial(target);
            if (r == null) { stopAll(); return; }
            // r = {seconds to ready, lowest, highest, average} while holding speed
            double wobble = r[2] - r[1];
            double err = Math.abs(r[3] - target);
            note(String.format("P %.0f: ready in %s, holds %.0f-%.0f rpm, avg %.0f",
                    p, r[0] < 0 ? "never" : String.format("%.2f s", r[0]), rpm(r[1]), rpm(r[2]), rpm(r[3])));
            // steady = wobble under 2% and average within 1.5%
            if (r[0] >= 0 && wobble < target * 0.02 && err < target * 0.015) bestP = p;
            if (wobble < fallbackWobble) { fallbackWobble = wobble; fallbackP = p; }
            if (!spinDown()) return;
        }
        double p = bestP > 0 ? bestP : fallbackP;
        String result = String.format("SHOOTER_P = %.1f, SHOOTER_I = 0, SHOOTER_D = 0, SHOOTER_F = %.2f", p, f);
        note("RESULT " + result);
        save();

        status = "done";
        while (opModeIsActive()) {
            telemetry.addData("put in BotTeleOp", result);
            telemetry.addLine(log.toString());
            telemetry.update();
        }
    }

    // spin up from stopped, then hold for 1.5 s. null if stopped early
    private double[] trial(double target) {
        o1.setVelocity(target);
        o2.setVelocity(target);
        ElapsedTime t = new ElapsedTime();
        double ready = -1;
        while (t.seconds() < 4) {
            if (!opModeIsActive()) return null;
            if (Math.abs(tps() - target) < target * BotTeleOp.READY_BAND) { ready = t.seconds(); break; }
            show();
        }
        double lo = 1e9, hi = -1e9, sum = 0;
        int n = 0;
        t.reset();
        while (t.seconds() < 1.5) {
            if (!opModeIsActive()) return null;
            double v = tps();
            lo = Math.min(lo, v);
            hi = Math.max(hi, v);
            sum += v;
            n++;
            show();
        }
        return new double[] {ready, lo, hi, sum / n};
    }

    // wait for the flywheels to stop
    private boolean spinDown() {
        status += " (slowing down)";
        o1.setVelocity(0);
        o2.setVelocity(0);
        o1.setPower(0);
        o2.setPower(0);
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < 6 && rpm(tps()) > 100) {
            if (!opModeIsActive()) return false;
            show();
        }
        return pause(500);
    }

    private boolean pause(long ms) {
        ElapsedTime t = new ElapsedTime();
        while (t.milliseconds() < ms) {
            if (!opModeIsActive()) return false;
            show();
        }
        return true;
    }

    private void stopAll() {
        o1.setPower(0);
        o2.setPower(0);
    }

    // average speed of both flywheels in ticks per second
    private double tps() {
        return (o1.getVelocity() + o2.getVelocity()) / 2;
    }

    private static double rpm(double tps) {
        return tps * 60 / BotTeleOp.TICKS_PER_REV;
    }

    private double battery() {
        double v = 0;
        for (VoltageSensor s : hardwareMap.voltageSensor) v = Math.max(v, s.getVoltage());
        return v;
    }

    private void show() {
        telemetry.addData("doing", status);
        telemetry.addData("outtake1 / outtake2", "%.0f / %.0f rpm", rpm(o1.getVelocity()), rpm(o2.getVelocity()));
        telemetry.addLine(log.toString());
        telemetry.update();
    }

    private void note(String s) {
        log.append(s).append('\n');
        RobotLog.ii("FlywheelTune", s);
    }

    private void save() {
        try (FileWriter w = new FileWriter("/sdcard/FIRST/flywheel_tune.txt")) {
            w.write(log.toString());
        } catch (Exception e) {
            RobotLog.ee("FlywheelTune", "could not save: " + e);
        }
    }
}
