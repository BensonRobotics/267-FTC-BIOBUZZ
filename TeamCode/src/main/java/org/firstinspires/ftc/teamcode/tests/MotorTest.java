package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "MotorTest", group = "Test")
public class MotorTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "fl_motor");
        DcMotor fr = hardwareMap.get(DcMotor.class, "fr_motor");
        DcMotor rl = hardwareMap.get(DcMotor.class, "rl_motor");
        DcMotor rr = hardwareMap.get(DcMotor.class, "rr_motor");
        fr.setDirection(DcMotor.Direction.REVERSE);
        rr.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();
        while (opModeIsActive()) {
            fl.setPower(gamepad1.x ? 0.4 : 0);
            fr.setPower(gamepad1.b ? 0.4 : 0);
            rl.setPower(gamepad1.a ? 0.4 : 0);
            rr.setPower(gamepad1.y ? 0.4 : 0);
            telemetry.addLine("X=FL  B=FR  A=RL  Y=RR");
            telemetry.update();
        }
    }
}