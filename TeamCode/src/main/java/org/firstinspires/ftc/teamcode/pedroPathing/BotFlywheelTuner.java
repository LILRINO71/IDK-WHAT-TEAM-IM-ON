package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Bot Flywheel Tuner", group = "1 Bot")
public class BotFlywheelTuner extends LinearOpMode {

    private static final String[] NAMES = {"P", "I", "D", "F"};
    private static final double[] STEPS = {1, 0.1, 0.1, 0.5};

    @Override
    public void runOpMode() {
        DcMotorEx outtake1 = hardwareMap.get(DcMotorEx.class, "outtake1");
        DcMotorEx outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.tryGet(DcMotorEx.class, "transfer");
        BotTeleOp.setDirections(
                hardwareMap.get(DcMotorEx.class, "FL"), hardwareMap.get(DcMotorEx.class, "BL"),
                hardwareMap.get(DcMotorEx.class, "FR"), hardwareMap.get(DcMotorEx.class, "BR"),
                intake, transfer, outtake1, outtake2);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        BotTeleOp.setupShooter(outtake1, outtake2);

        double[] pidf = {BotTeleOp.SHOOTER_P, BotTeleOp.SHOOTER_I, BotTeleOp.SHOOTER_D, BotTeleOp.SHOOTER_F};
        double rpm = BotTeleOp.SHOOTER_RPM;
        int sel = 3;
        boolean on = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastY = false, lastX = false;
        double dipMin = 0, recoverS = 0;
        boolean wasReady = false, dipping = false;
        ElapsedTime dipTimer = new ElapsedTime();

        telemetry.addLine("start with F: raise it until the speed is close with P = 0, then add P");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) on = true;
            if (gamepad1.b) on = false;
            if (gamepad1.dpad_up && !lastUp) rpm += 100;
            if (gamepad1.dpad_down && !lastDown) rpm = Math.max(0, rpm - 100);
            if (gamepad1.dpad_right && !lastRight) sel = (sel + 1) % 4;
            if (gamepad1.dpad_left && !lastLeft) sel = (sel + 3) % 4;
            boolean changed = false;
            if (gamepad1.y && !lastY) { pidf[sel] += STEPS[sel]; changed = true; }
            if (gamepad1.x && !lastX) { pidf[sel] = Math.max(0, pidf[sel] - STEPS[sel]); changed = true; }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastY = gamepad1.y;
            lastX = gamepad1.x;
            if (changed) {
                outtake1.setVelocityPIDFCoefficients(pidf[0], pidf[1], pidf[2], pidf[3]);
                outtake2.setVelocityPIDFCoefficients(pidf[0], pidf[1], pidf[2], pidf[3]);
            }

            double target = on ? rpm : 0;
            BotTeleOp.setRpm(outtake1, outtake2, target);
            double rpm1 = BotTeleOp.rpmOf(outtake1), rpm2 = BotTeleOp.rpmOf(outtake2);
            double avg = (rpm1 + rpm2) / 2;
            boolean ready = target > 0 && BotTeleOp.near(rpm1, target) && BotTeleOp.near(rpm2, target);

            // hold RB to feed balls and watch how far the speed drops and how fast it comes back
            double feed = gamepad1.right_bumper ? BotTeleOp.FEED_POWER : 0;
            if (gate != null) gate.setPosition(feed > 0 ? BotTeleOp.GATE_OPEN : BotTeleOp.GATE_CLOSED);
            intake.setPower(feed);
            if (transfer != null) transfer.setPower(feed);
            if (wasReady && !ready && target > 0) {
                dipping = true;
                dipMin = avg;
                dipTimer.reset();
            }
            if (dipping) {
                dipMin = Math.min(dipMin, avg);
                if (ready) {
                    dipping = false;
                    recoverS = dipTimer.seconds();
                }
            }
            wasReady = ready;

            telemetry.addData("target", "%.0f rpm  %s", target, ready ? "READY" : "");
            telemetry.addData("outtake1 / outtake2", "%.0f / %.0f", rpm1, rpm2);
            telemetry.addData("last shot", "dropped to %.0f, back in %.2f s", dipMin, recoverS);
            telemetry.addData("editing", NAMES[sel]);
            telemetry.addData("put in BotTeleOp", "SHOOTER_RPM = %.0f, SHOOTER_P = %.1f, SHOOTER_I = %.1f, SHOOTER_D = %.1f, SHOOTER_F = %.1f",
                    rpm, pidf[0], pidf[1], pidf[2], pidf[3]);
            telemetry.addLine("A on, B off, dpad up/down rpm, dpad left/right pick P I D F, Y/X raise/lower it, hold RB feed");
            telemetry.update();
        }
    }
}
