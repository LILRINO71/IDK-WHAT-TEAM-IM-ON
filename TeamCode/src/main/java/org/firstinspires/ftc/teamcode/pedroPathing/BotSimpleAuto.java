package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.robot.Alliance;

// shoot the preloads, then park. timed, no pathing, no odometry needed
// set the times below on red. blue flips turns and strafes
@Autonomous(name = "Bot Simple Auto (shoot + park)", group = "1 Bot", preselectTeleOp = "Bot TeleOp ★")
public class BotSimpleAuto extends LinearOpMode {

    public static double DRIVE_POWER = 0.4;

    // drive to the shooting spot first. 0 = shoot from where it starts
    public static double TO_SHOOT_FORWARD_S = 0;   // + forward, - backward
    public static double TO_SHOOT_TURN_S = 0;      // + turn left, - turn right

    // shooter runs on plain power until the outtake encoders work
    public static double SHOOT_POWER = 0.75;
    // 0 = intake, transfer and shooter all start together
    public static double SPINUP_S = 0;
    // how long everything runs to shoot the preloads
    public static double FEED_S = 10.0;

    // then park
    public static double PARK_TURN_S = 0;          // + turn left, - turn right
    public static double PARK_FORWARD_S = 1.0;     // + forward, - backward
    public static double PARK_STRAFE_S = 0;        // + left, - right

    private DcMotorEx fl, bl, fr, br, intake, transfer, outtake1, outtake2;
    private Alliance alliance = Alliance.RED;
    private double delay = 0;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotorEx.class, "FL");
        bl = hardwareMap.get(DcMotorEx.class, "BL");
        fr = hardwareMap.get(DcMotorEx.class, "FR");
        br = hardwareMap.get(DcMotorEx.class, "BR");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.tryGet(DcMotorEx.class, "transfer");
        outtake1 = hardwareMap.get(DcMotorEx.class, "outtake1");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        BotTeleOp.setDirections(fl, bl, fr, br, intake, transfer, outtake1, outtake2);
        for (DcMotorEx m : new DcMotorEx[] {fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        for (DcMotorEx m : new DcMotorEx[] {intake, outtake1, outtake2}) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (transfer != null) transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        boolean lastUp = false, lastDown = false;
        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            if (gamepad1.dpad_up && !lastUp) delay += 0.5;
            if (gamepad1.dpad_down && !lastDown) delay = Math.max(0, delay - 0.5);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            telemetry.addData("alliance", "%s   (gp1 x blue, b red)", alliance);
            telemetry.addData("delay", "%.1f s   (dpad up/down)", delay);
            telemetry.update();
        }
        // blue is mirrored, so turns and strafes go the other way
        double m = alliance == Alliance.RED ? 1 : -1;

        if (!waitFor(delay, "delay")) return;

        // spin up while driving to the shooting spot
        setShooter(SHOOT_POWER);
        ElapsedTime spin = new ElapsedTime();
        if (!move(TO_SHOOT_FORWARD_S, 0, 0, "to shooting spot")) return;
        if (!move(0, 0, m * TO_SHOOT_TURN_S, "aiming")) return;
        if (!waitFor(SPINUP_S - spin.seconds(), "spinning up")) return;

        intake.setPower(BotTeleOp.FEED_POWER);
        if (transfer != null) transfer.setPower(BotTeleOp.FEED_POWER);
        if (!waitFor(FEED_S, "shooting")) return;
        intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        setShooter(0);

        if (!move(0, 0, m * PARK_TURN_S, "turning to park")) return;
        if (!move(PARK_FORWARD_S, 0, 0, "parking")) return;
        if (!move(0, m * PARK_STRAFE_S, 0, "parking")) return;
        waitFor(30, "done");
    }

    // each of forward, left, turn is a time in seconds, the sign is the direction. only one should be set
    private boolean move(double forwardS, double leftS, double turnS, String what) {
        double secs = Math.abs(forwardS) + Math.abs(leftS) + Math.abs(turnS);
        if (secs == 0) return opModeIsActive();
        double y = Math.signum(forwardS) * DRIVE_POWER;
        double x = -Math.signum(leftS) * DRIVE_POWER;
        // turning left is negative rx in BotTeleOp
        double rx = -Math.signum(turnS) * DRIVE_POWER;
        fl.setPower(y + x + rx);
        bl.setPower(y - x + rx);
        fr.setPower(y - x - rx);
        br.setPower(y + x - rx);
        boolean ok = waitFor(secs, what);
        fl.setPower(0);
        bl.setPower(0);
        fr.setPower(0);
        br.setPower(0);
        return ok && waitFor(0.3, what);
    }

    private void setShooter(double p) {
        outtake1.setPower(p);
        outtake2.setPower(p);
    }

    private boolean waitFor(double secs, String what) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < secs) {
            if (!opModeIsActive()) return false;
            telemetry.addData("step", what);
            telemetry.addData("alliance", alliance);
            telemetry.update();
        }
        return opModeIsActive();
    }
}
