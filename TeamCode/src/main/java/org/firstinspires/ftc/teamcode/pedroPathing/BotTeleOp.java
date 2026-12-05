package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedroPathing.robot.Alliance;

@TeleOp(name = "Bot TeleOp ★", group = "1 Bot")
public class BotTeleOp extends LinearOpMode {

    // flip these in Bot Device Test with Y and copy the numbers here
    public static boolean FL_REVERSE = true;
    public static boolean BL_REVERSE = true;
    public static boolean FR_REVERSE = false;
    public static boolean BR_REVERSE = false;
    public static boolean INTAKE_REVERSE = true;
    public static boolean TRANSFER_REVERSE = true;
    public static boolean OUTTAKE1_REVERSE = true;
    public static boolean OUTTAKE2_REVERSE = false;

    public static double INTAKE_POWER = 1.0;
    public static double FEED_POWER = 1.0;

    // false until the outtake encoders read: shooter runs on plain power instead of rpm
    public static boolean SHOOTER_ENCODERS = false;
    public static double SHOOTER_POWER = 1.0;
    // with no encoders, feed this long after the shooter starts
    public static double SPINUP_S = 0.8;

    // flywheel speed in motor rpm, tune with Bot Flywheel Tuner
    public static double SHOOTER_RPM = 6000;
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

    // limelight on the shooter side. hold gp1 RB to turn the robot onto the HIVE tags
    public static int LIMELIGHT_PIPELINE = 0;
    public static double AIM_P = 0.02;
    public static double AIM_MAX = 0.5;
    public static double AIM_TOLERANCE_DEG = 1.5;
    // aim trim in degrees, change with gp1 dpad left/right
    public static double AIM_TRIM_DEG = 0;
    // rpm from tag distance: shoot from close and far, copy the distance + rpm pairs here, then set AUTO_RPM = true
    public static boolean AUTO_RPM = false;
    public static double DIST_CLOSE = 40, RPM_CLOSE = 3200;
    public static double DIST_FAR = 100, RPM_FAR = 4200;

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
        if (!SHOOTER_ENCODERS) {
            outtake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            outtake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        ElapsedTime spinTimer = new ElapsedTime();
        if (pinpoint != null) pinpoint.resetPosAndIMU();
        IMU imu = pinpoint == null ? hardwareMap.tryGet(IMU.class, "imu") : null;
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        }
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        }

        double rpm = SHOOTER_RPM, boost = NECTAR_BOOST;
        boolean shooterOn = false, fieldCentric = pinpoint != null || imu != null;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastBack = false, lastAimLeft = false, lastAimRight = false;
        Alliance alliance = Alliance.RED;

        telemetry.addLine("Bot TeleOp ready");
        if (transfer == null) telemetry.addLine("no transfer motor in config, intake does both");
        if (gate == null) telemetry.addLine("no gate servo in config");
        if (limelight == null) telemetry.addLine("no limelight in config, no auto aim");
        if (pinpoint == null) telemetry.addLine(imu != null ? "no pinpoint, using the Control Hub imu" : "no pinpoint or imu, robot-centric drive");
        telemetry.update();
        while (opModeInInit()) {
            if (gamepad1.x) alliance = Alliance.BLUE;
            if (gamepad1.b) alliance = Alliance.RED;
            telemetry.addData("alliance", "%s   (gp1 x blue, b red)", alliance);
            telemetry.update();
        }

        while (opModeIsActive()) {
            // straight stick to power, full stick = full power
            double y = deadband(-gamepad1.left_stick_y);
            double x = deadband(gamepad1.left_stick_x);
            double rx = deadband(gamepad1.right_stick_x);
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
            double[] tag = limelight == null ? null : hiveTag(limelight, alliance);
            if (gamepad1.dpad_left && !lastAimLeft) AIM_TRIM_DEG -= 0.5;
            if (gamepad1.dpad_right && !lastAimRight) AIM_TRIM_DEG += 0.5;
            lastAimLeft = gamepad1.dpad_left;
            lastAimRight = gamepad1.dpad_right;
            boolean aimed = false;
            if (gamepad1.right_bumper && tag != null) {
                double err = tag[0] - AIM_TRIM_DEG;
                aimed = Math.abs(err) < AIM_TOLERANCE_DEG;
                rx = aimed ? 0 : Math.max(-AIM_MAX, Math.min(AIM_MAX, AIM_P * err));
                if (aimed) gamepad1.rumble(50);
            }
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
            double base = AUTO_RPM && tag != null ? rpmForDistance(tag[1]) : rpm;
            double target = (shooterOn || shoot) ? base * (nectar ? 1 + boost : 1) : 0;
            double rpm1 = rpmOf(outtake1), rpm2 = rpmOf(outtake2);
            boolean ready;
            if (SHOOTER_ENCODERS) {
                setRpm(outtake1, outtake2, target);
                ready = target > 0 && near(rpm1, target) && near(rpm2, target);
            } else {
                // no speed reading, so ready means it has been spinning for SPINUP_S
                double p = target > 0 ? SHOOTER_POWER : 0;
                outtake1.setPower(p);
                outtake2.setPower(p);
                if (p == 0) spinTimer.reset();
                ready = p > 0 && spinTimer.seconds() > SPINUP_S;
            }

            // the transfer only runs when shooting so balls wait below the flywheel. X feeds without waiting for speed
            boolean feed = (shoot && ready) || gamepad2.x;
            boolean gateOpen = feed;
            if (gate != null) gate.setPosition(gateOpen ? GATE_OPEN : GATE_CLOSED);

            double in = 0, up = 0;
            if (gamepad2.left_trigger > 0.1) { in = -INTAKE_POWER; up = -FEED_POWER; }
            else if (feed) { in = FEED_POWER; up = FEED_POWER; }
            else if (gamepad2.right_trigger > 0.1) in = INTAKE_POWER;
            intake.setPower(in);
            if (transfer != null) transfer.setPower(up);
            if (shoot && !ready) gamepad2.rumble(50);

            telemetry.addData("shooter", "%s  target %.0f  1: %.0f  2: %.0f",
                    ready ? "READY" : (target > 0 ? "spinning up" : "off"), target, rpm1, rpm2);
            telemetry.addData("put in the code", "SHOOTER_RPM = %.0f, NECTAR_BOOST = %.2f", rpm, boost);
            if (limelight != null) telemetry.addData("hive tags", tag == null ? "not seen"
                    : String.format("%s  off by %.1f deg  distance %.0f in  trim %.1f", aimed ? "AIMED" : "", tag[0] - AIM_TRIM_DEG, tag[1], AIM_TRIM_DEG));
            if (tag != null) telemetry.addData("put in the code", "distance %.0f in, rpm %.0f, AIM_TRIM_DEG = %.1f", tag[1], rpm, AIM_TRIM_DEG);
            telemetry.addData("drive", "%s  heading %.1f", fieldCentric ? "field-centric" : "robot-centric", Math.toDegrees(heading));
            telemetry.addLine("gp1: drive, hold RB auto aim, dpad left/right aim trim, Y reset heading, BACK field/robot centric");
            telemetry.addLine("gp2: A shooter on, B off, hold RB shoot, hold LB NECTAR, RT intake, LT reverse,"
                    + " X feed now, dpad up/down rpm, dpad left/right NECTAR boost");
            telemetry.update();
        }
    }

    // returns {degrees off center, distance in inches} averaged over this alliance's HIVE tags, or null
    static double[] hiveTag(Limelight3A limelight, Alliance alliance) {
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 150) return null;
        double tx = 0, dist = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
            int id = t.getFiducialId();
            boolean mine = alliance == Alliance.RED ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
            if (!mine) continue;
            Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            tx += t.getTargetXDegrees();
            dist += Math.hypot(p.x, p.z);
            n++;
        }
        return n == 0 ? null : new double[] {tx / n, dist / n};
    }

    static double rpmForDistance(double d) {
        double t = Math.max(0, Math.min(1, (d - DIST_CLOSE) / (DIST_FAR - DIST_CLOSE)));
        return RPM_CLOSE + t * (RPM_FAR - RPM_CLOSE);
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

    public static DcMotorSimple.Direction dir(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }
}
