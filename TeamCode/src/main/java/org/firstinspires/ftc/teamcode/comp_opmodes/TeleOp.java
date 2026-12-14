package org.firstinspires.ftc.teamcode.comp_opmodes;

import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.TurretSystem;

public class TeleOp extends LinearOpMode {
    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor rearLeftMotor;
    DcMotor rearRightMotor;
    DcMotor intake;
    DcMotor feedMotor;
    Localizer localizer;

    final double intakeSpeed = -0.75;
    final double feedSpeed = -0.8;

    TurretSystem turretSystem;
    @Override
    public void runOpMode(){
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "fl_motor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "fr_motor");
        rearLeftMotor = hardwareMap.get(DcMotorEx.class, "rl_motor");
        rearRightMotor = hardwareMap.get(DcMotorEx.class, "rr_motor");

        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        rearRightMotor.setDirection(DcMotor.Direction.REVERSE);

        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        feedMotor = hardwareMap.get(DcMotor.class, "feed_motor");

        turretSystem = new TurretSystem();

        waitForStart();

        while(opModeIsActive()){
            localizer.update();
            double heading = localizer.pose().heading();
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            if (gamepad1.optionsWasPressed()) localizer.setHeading(0);

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            frontLeftMotor.setPower((rotY + rotX + rx) / denom);
            rearLeftMotor.setPower((rotY - rotX + rx) / denom);
            frontRightMotor.setPower((rotY - rotX - rx) / denom);
            rearRightMotor.setPower((rotY + rotX - rx) / denom);

            if(gamepad1.right_bumper){
                feedMotor.setPower(feedSpeed);
            }
            else if(gamepad1.left_bumper){
                feedMotor.setPower(-feedSpeed);
            }
            else{
                feedMotor.setPower(0);
            }

            if(gamepad1.right_trigger_pressed){
                intake.setPower(intakeSpeed);
            }
            else if(gamepad1.left_trigger_pressed){
                intake.setPower(-intakeSpeed);
            }
            else{
                intake.setPower(0);
            }
        }
    }
}
