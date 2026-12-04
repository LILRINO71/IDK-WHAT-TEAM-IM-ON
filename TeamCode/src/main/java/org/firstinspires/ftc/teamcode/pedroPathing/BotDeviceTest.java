package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedroPathing.robot.Alliance;

@TeleOp(name = "Bot Device Test", group = "1 Bot")
public class BotDeviceTest extends LinearOpMode {

    private static final String[] MOTORS = {"FL", "BL", "FR", "BR", "intake", "transfer", "outtake1", "outtake2"};

    @Override
    public void runOpMode() {
        DcMotorEx[] motors = new DcMotorEx[MOTORS.length];
        for (int i = 0; i < MOTORS.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, MOTORS[i]);
            if (motors[i] != null) {
                motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint != null) pinpoint.resetPosAndIMU();
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(BotTeleOp.HUB_LOGO, BotTeleOp.HUB_USB)));
            imu.resetYaw();
        }

        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(BotTeleOp.LIMELIGHT_PIPELINE);
            limelight.start();
        }

        int sel = 0;
        double gatePos = BotTeleOp.GATE_CLOSED;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastY = false;

        telemetry.addLine("lift the wheels off the ground first");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_down && !lastDown) sel = (sel + 1) % MOTORS.length;
            if (gamepad1.dpad_up && !lastUp) sel = (sel + MOTORS.length - 1) % MOTORS.length;
            if (gamepad1.y && !lastY) flip(sel);
            if (gamepad1.dpad_right && !lastRight) gatePos = Math.min(1, gatePos + BotTeleOp.GATE_STEP);
            if (gamepad1.dpad_left && !lastLeft) gatePos = Math.max(0, gatePos - BotTeleOp.GATE_STEP);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastY = gamepad1.y;
            if (gate != null) gate.setPosition(gatePos);

            for (int i = 0; i < motors.length; i++) {
                if (motors[i] == null) continue;
                motors[i].setDirection(BotTeleOp.dir(reversed(i)));
                motors[i].setPower(i == sel && gamepad1.a ? 0.5 : 0);
            }

            for (int i = 0; i < motors.length; i++) {
                DcMotorEx m = motors[i];
                String state = m == null ? "NOT IN CONFIG"
                        : String.format("port %d  ticks %d  %.2f A  %s", m.getPortNumber(), m.getCurrentPosition(),
                        m.getCurrent(CurrentUnit.AMPS), reversed(i) ? "REVERSE" : "forward");
                telemetry.addData((i == sel ? ">> " : "   ") + MOTORS[i], state);
            }
            // copy the closed number to GATE_CLOSED and the open number to GATE_OPEN
            telemetry.addData("gate", gate == null ? "NOT IN CONFIG" : String.format("position %.2f", gatePos));
            if (pinpoint != null) {
                pinpoint.update();
                Pose2D p = pinpoint.getPosition();
                // push the robot forward: x goes up. push it left: y goes up
                telemetry.addData("pinpoint", "x %.1f in  y %.1f in  heading %.1f",
                        p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH), p.getHeading(AngleUnit.DEGREES));
            } else {
                telemetry.addData("pinpoint", "NOT IN CONFIG");
            }
            // turn the robot left: heading goes up. if not, HUB_LOGO / HUB_USB in BotTeleOp are wrong
            telemetry.addData("hub imu", imu == null ? "NOT IN CONFIG"
                    : String.format("heading %.1f", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)));
            if (limelight == null) {
                telemetry.addData("limelight", "NOT IN CONFIG");
            } else {
                for (Alliance a : Alliance.values()) {
                    double[] tag = BotTeleOp.hiveTag(limelight, a);
                    telemetry.addData("limelight " + a, tag == null ? "no tags"
                            : String.format("off by %.1f deg  distance %.0f in", tag[0], tag[1]));
                }
            }
            telemetry.addData("put in BotTeleOp", "FL %b BL %b FR %b BR %b intake %b transfer %b outtake1 %b outtake2 %b",
                    BotTeleOp.FL_REVERSE, BotTeleOp.BL_REVERSE, BotTeleOp.FR_REVERSE, BotTeleOp.BR_REVERSE,
                    BotTeleOp.INTAKE_REVERSE, BotTeleOp.TRANSFER_REVERSE, BotTeleOp.OUTTAKE1_REVERSE, BotTeleOp.OUTTAKE2_REVERSE);
            telemetry.addLine("dpad up/down pick motor, hold A run it, Y flip it, dpad left/right move gate. wheels forward = robot forward");
            telemetry.update();
        }
    }

    private static boolean reversed(int i) {
        switch (i) {
            case 0: return BotTeleOp.FL_REVERSE;
            case 1: return BotTeleOp.BL_REVERSE;
            case 2: return BotTeleOp.FR_REVERSE;
            case 3: return BotTeleOp.BR_REVERSE;
            case 4: return BotTeleOp.INTAKE_REVERSE;
            case 5: return BotTeleOp.TRANSFER_REVERSE;
            case 6: return BotTeleOp.OUTTAKE1_REVERSE;
            default: return BotTeleOp.OUTTAKE2_REVERSE;
        }
    }

    private static void flip(int i) {
        switch (i) {
            case 0: BotTeleOp.FL_REVERSE = !BotTeleOp.FL_REVERSE; break;
            case 1: BotTeleOp.BL_REVERSE = !BotTeleOp.BL_REVERSE; break;
            case 2: BotTeleOp.FR_REVERSE = !BotTeleOp.FR_REVERSE; break;
            case 3: BotTeleOp.BR_REVERSE = !BotTeleOp.BR_REVERSE; break;
            case 4: BotTeleOp.INTAKE_REVERSE = !BotTeleOp.INTAKE_REVERSE; break;
            case 5: BotTeleOp.TRANSFER_REVERSE = !BotTeleOp.TRANSFER_REVERSE; break;
            case 6: BotTeleOp.OUTTAKE1_REVERSE = !BotTeleOp.OUTTAKE1_REVERSE; break;
            default: BotTeleOp.OUTTAKE2_REVERSE = !BotTeleOp.OUTTAKE2_REVERSE;
        }
    }
}
