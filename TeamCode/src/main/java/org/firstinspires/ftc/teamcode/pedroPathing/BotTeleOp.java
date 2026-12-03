package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Bot TeleOp ★", group = "1 Bot")
public class BotTeleOp extends LinearOpMode {

    // flip these in Bot Device Test with Y and copy the numbers here
    public static boolean FL_REVERSE = true;
    public static boolean BL_REVERSE = true;
    public static boolean FR_REVERSE = false;
    public static boolean BR_REVERSE = false;
    public static boolean INTAKE_REVERSE = false;
    public static boolean TRANSFER_REVERSE = false;
    public static boolean OUTTAKE1_REVERSE = false;
    public static boolean OUTTAKE2_REVERSE = true;

    public static double INTAKE_POWER = 1.0;
    public static double FEED_POWER = 1.0;

    // flywheel speed in motor rpm, tune with Bot Flywheel Tuner
    public static double SHOOTER_RPM = 3500;
    public static double RPM_STEP = 50;
    // extra speed while LB is held for a NECTAR
    public static double NECTAR_BOOST = 0.04;
    public static double BOOST_STEP = 0.01;
    public static double READY_BAND = 0.03;
    public static double TICKS_PER_REV = 28;
    public static double SHOOTER_P = 10;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    public static double SHOOTER_F = 12;

    // gate servo positions, find them in Bot Device Test and copy them here
    public static double GATE_CLOSED = 0.5;
    public static double GATE_OPEN = 0.8;
    public static double GATE_STEP = 0.02;

    public static double STICK_DEADBAND = 0.05;

    // which way the Control Hub logo and USB ports face on the robot (used when there is no pinpoint)
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BR");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.tryGet(DcMotorEx.class, "transfer");
        DcMotorEx outtake1 = hardwareMap.get(DcMotorEx.class, "outtake1");
        DcMotorEx outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        setDirections(fl, bl, fr, br, intake, transfer, outtake1, outtake2);
        for (DcMotorEx m : new DcMotorEx[] {fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (transfer != null) transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setupShooter(outtake1, outtake2);
        if (pinpoint != null) pinpoint.resetPosAndIMU();
        IMU imu = pinpoint == null ? hardwareMap.tryGet(IMU.class, "imu") : null;
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        }

        double rpm = SHOOTER_RPM, boost = NECTAR_BOOST;
        boolean shooterOn = false, fieldCentric = pinpoint != null || imu != null;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastBack = false;

        telemetry.addLine("Bot TeleOp ready");
        if (transfer == null) telemetry.addLine("no transfer motor in config, intake does both");
        if (gate == null) telemetry.addLine("no gate servo in config");
        if (pinpoint == null) telemetry.addLine(imu != null ? "no pinpoint, using the Control Hub imu" : "no pinpoint or imu, robot-centric drive");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double y = Math.pow(deadband(-gamepad1.left_stick_y), 3);
            double x = Math.pow(deadband(gamepad1.left_stick_x), 3);
            double rx = Math.pow(deadband(gamepad1.right_stick_x), 3);
            double heading = 0;
            if (pinpoint != null) {
                pinpoint.update();
                heading = pinpoint.getHeading(AngleUnit.RADIANS);
                if (gamepad1.y) pinpoint.setHeading(0, AngleUnit.RADIANS);
            } else if (imu != null) {
                heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                if (gamepad1.y) imu.resetYaw();
            }
            if (gamepad1.back && !lastBack && (pinpoint != null || imu != null)) fieldCentric = !fieldCentric;
            lastBack = gamepad1.back;
            double h = fieldCentric ? heading : 0;
            double rotX = (x * Math.cos(-h) - y * Math.sin(-h)) * 1.1;
            double rotY = x * Math.sin(-h) + y * Math.cos(-h);
            double d = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
            fl.setPower((rotY + rotX + rx) / d);
            bl.setPower((rotY - rotX + rx) / d);
            fr.setPower((rotY - rotX - rx) / d);
            br.setPower((rotY + rotX - rx) / d);

            if (gamepad2.a) shooterOn = true;
            if (gamepad2.b) shooterOn = false;
            if (gamepad2.dpad_up && !lastUp) rpm += RPM_STEP;
            if (gamepad2.dpad_down && !lastDown) rpm = Math.max(0, rpm - RPM_STEP);
            if (gamepad2.dpad_right && !lastRight) boost += BOOST_STEP;
            if (gamepad2.dpad_left && !lastLeft) boost = Math.max(0, boost - BOOST_STEP);
            lastUp = gamepad2.dpad_up;
            lastDown = gamepad2.dpad_down;
            lastLeft = gamepad2.dpad_left;
            lastRight = gamepad2.dpad_right;

            boolean shoot = gamepad2.right_bumper;
            boolean nectar = gamepad2.left_bumper;
            double target = (shooterOn || shoot) ? rpm * (nectar ? 1 + boost : 1) : 0;
            setRpm(outtake1, outtake2, target);
            double rpm1 = rpmOf(outtake1), rpm2 = rpmOf(outtake2);
            boolean ready = target > 0 && near(rpm1, target) && near(rpm2, target);

            // RB opens the gate once the flywheel is up to speed, X opens it by hand to clear a jam
            boolean feed = shoot && ready;
            boolean gateOpen = feed || gamepad2.x;
            if (gate != null) gate.setPosition(gateOpen ? GATE_OPEN : GATE_CLOSED);

            double in = 0;
            if (gamepad2.left_trigger > 0.1) in = -INTAKE_POWER;
            else if (feed) in = FEED_POWER;
            else if (gamepad2.right_trigger > 0.1) in = INTAKE_POWER;
            intake.setPower(in);
            if (transfer != null) transfer.setPower(in);
            if (shoot && !ready) gamepad2.rumble(50);

            telemetry.addData("shooter", "%s  target %.0f  1: %.0f  2: %.0f",
                    ready ? "READY" : (target > 0 ? "spinning up" : "off"), target, rpm1, rpm2);
            telemetry.addData("put in the code", "SHOOTER_RPM = %.0f, NECTAR_BOOST = %.2f", rpm, boost);
            telemetry.addData("gate", gate == null ? "NOT IN CONFIG" : (gateOpen ? "OPEN" : "closed"));
            telemetry.addData("drive", "%s  heading %.1f", fieldCentric ? "field-centric" : "robot-centric", Math.toDegrees(heading));
            telemetry.addLine("gp1: drive, Y reset heading, BACK field/robot centric");
            telemetry.addLine("gp2: A shooter on, B off, hold RB shoot, hold LB NECTAR, RT intake, LT reverse,"
                    + " X open gate, dpad up/down rpm, dpad left/right NECTAR boost");
            telemetry.update();
        }
    }

    static void setDirections(DcMotorEx fl, DcMotorEx bl, DcMotorEx fr, DcMotorEx br,
                              DcMotorEx intake, DcMotorEx transfer, DcMotorEx outtake1, DcMotorEx outtake2) {
        fl.setDirection(dir(FL_REVERSE));
        bl.setDirection(dir(BL_REVERSE));
        fr.setDirection(dir(FR_REVERSE));
        br.setDirection(dir(BR_REVERSE));
        intake.setDirection(dir(INTAKE_REVERSE));
        if (transfer != null) transfer.setDirection(dir(TRANSFER_REVERSE));
        outtake1.setDirection(dir(OUTTAKE1_REVERSE));
        outtake2.setDirection(dir(OUTTAKE2_REVERSE));
    }

    static void setupShooter(DcMotorEx outtake1, DcMotorEx outtake2) {
        for (DcMotorEx m : new DcMotorEx[] {outtake1, outtake2}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);
        }
    }

    static void setRpm(DcMotorEx outtake1, DcMotorEx outtake2, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60;
        outtake1.setVelocity(tps);
        outtake2.setVelocity(tps);
    }

    static double rpmOf(DcMotorEx m) {
        return m.getVelocity() * 60 / TICKS_PER_REV;
    }

    static boolean near(double rpm, double target) {
        return Math.abs(rpm - target) < target * READY_BAND;
    }

    static DcMotorSimple.Direction dir(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }
}
