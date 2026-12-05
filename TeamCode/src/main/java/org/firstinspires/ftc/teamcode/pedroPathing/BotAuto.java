package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.api.Paths.line;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.robot.Alliance;
import org.firstinspires.ftc.teamcode.pedroPathing.robot.Field;

@Autonomous(name = "Bot Auto (Pedro)", group = "1 Bot", preselectTeleOp = "Bot TeleOp ★")
public class BotAuto extends OpMode {

    // red field inches, 0,0 is the field center, x toward the blue wall, y away from the audience. blue is mirrored
    public static double START_X = -40, START_Y = -61.5, START_HEADING = 90;
    // how far from the HIVE mouth the robot stops to shoot
    public static double SHOOT_DISTANCE = 38;
    public static double PARK_X = -58, PARK_Y = 38;
    // robot heading minus shot direction: -90 because the shooter fires out the left side
    public static double AIM_OFFSET_DEG = -90;
    public static double SHOOT_SECONDS = 4;

    enum Step { DELAY, TO_SHOOT, SHOOT, PARK, DONE }

    private Follower follower;
    private DcMotorEx intake, transfer, outtake1, outtake2;
    private Servo gate;
    private Alliance alliance = Alliance.RED;
    private int upSide = -1;
    private double delay = 0;
    private Step step;
    private final ElapsedTime stepTime = new ElapsedTime();
    private boolean lastUp, lastDown, lastLeft, lastRight;
    private Pose shootPose, parkPose;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.tryGet(DcMotorEx.class, "transfer");
        outtake1 = hardwareMap.get(DcMotorEx.class, "outtake1");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        gate = hardwareMap.tryGet(Servo.class, "gate");
        BotTeleOp.setDirections(
                hardwareMap.get(DcMotorEx.class, "FL"), hardwareMap.get(DcMotorEx.class, "BL"),
                hardwareMap.get(DcMotorEx.class, "FR"), hardwareMap.get(DcMotorEx.class, "BR"),
                intake, transfer, outtake1, outtake2);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (transfer != null) transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BotTeleOp.setupShooter(outtake1, outtake2);
        if (gate != null) gate.setPosition(BotTeleOp.GATE_CLOSED);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b) alliance = Alliance.RED;
        if (gamepad1.dpad_left && !lastLeft) upSide = -1;
        if (gamepad1.dpad_right && !lastRight) upSide = 1;
        if (gamepad1.dpad_up && !lastUp) delay += 0.5;
        if (gamepad1.dpad_down && !lastDown) delay = Math.max(0, delay - 0.5);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        follower.setPose(Field.forAlliance(alliance, START_X, START_Y, START_HEADING));
        telemetry.addData("alliance", "%s   (x blue, b red)", alliance);
        telemetry.addData("up CELL", "%s side   (dpad left audience, right far)", upSide < 0 ? "audience" : "far");
        telemetry.addData("delay", "%.1f s   (dpad up/down)", delay);
        telemetry.addLine("back of the robot against the audience wall at the start mark");
        telemetry.update();
    }

    @Override
    public void start() {
        // the up CELL looks the same from both alliances, so the red side's choice is mirrored for blue
        double redUp = alliance == Alliance.RED ? upSide : -upSide;
        double mouthX = Alliance.RED.hiveX(), mouthY = Field.mouthY((int) redUp);
        shootPose = Field.forAlliance(alliance, mouthX - SHOOT_DISTANCE, mouthY, AIM_OFFSET_DEG);
        parkPose = Field.forAlliance(alliance, PARK_X, PARK_Y, 90);
        go(Step.DELAY);
    }

    @Override
    public void loop() {
        follower.update();
        double t = stepTime.seconds();
        boolean spin = step == Step.TO_SHOOT || step == Step.SHOOT;
        double target = spin ? BotTeleOp.SHOOTER_RPM : 0;
        BotTeleOp.setRpm(outtake1, outtake2, target);
        boolean ready = spin && BotTeleOp.near(BotTeleOp.rpmOf(outtake1), target) && BotTeleOp.near(BotTeleOp.rpmOf(outtake2), target);
        boolean feeding = step == Step.SHOOT && ready;
        if (gate != null) gate.setPosition(feeding ? BotTeleOp.GATE_OPEN : BotTeleOp.GATE_CLOSED);
        double feed = feeding ? BotTeleOp.FEED_POWER : 0;
        intake.setPower(feed);
        if (transfer != null) transfer.setPower(feed);

        switch (step) {
            case DELAY:
                if (t >= delay) {
                    driveTo(shootPose);
                    go(Step.TO_SHOOT);
                }
                break;
            case TO_SHOOT:
                if (!follower.isBusy() || t > 5) go(Step.SHOOT);
                break;
            case SHOOT:
                if (t >= SHOOT_SECONDS) {
                    driveTo(parkPose);
                    go(Step.PARK);
                }
                break;
            case PARK:
                if (!follower.isBusy() || t > 6) go(Step.DONE);
                break;
            case DONE:
                break;
        }

        Pose p = follower.pose();
        telemetry.addData("step", step);
        telemetry.addData("pose", "x %.1f  y %.1f  heading %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("shooter", "%s  %.0f / %.0f", ready ? "READY" : "", BotTeleOp.rpmOf(outtake1), BotTeleOp.rpmOf(outtake2));
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        BotTeleOp.setRpm(outtake1, outtake2, 0);
    }

    private void driveTo(Pose end) {
        Pose here = follower.pose();
        // straight line, turning from the current heading to the end heading
        Path path = line(here, end).linear(here.heading(), end.heading());
        follower.follow(path);
    }

    private void go(Step s) {
        step = s;
        stepTime.reset();
    }
}
