package org.firstinspires.ftc.teamcode.basic_opmodes;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Basic Chassis", group = "Basic")
public class basic_chassis extends LinearOpMode {
    public DcMotor frontLeftMotor;
    public DcMotor frontRightMotor;
    public DcMotor rearLeftMotor;
    public DcMotor rearRightMotor;
    public IMU imu;
    public final double turnSpeed = 0.7;
    public final double strafeSpeed = 0.4;
    public final double moveSpeed = 0.2;
    @Override
    public void runOpMode(){
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT));
        imu.initialize(parameters);
        imu.resetYaw();
        frontLeftMotor = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightMotor = hardwareMap.get(DcMotor.class, "front_right_drive");
        rearLeftMotor = hardwareMap.get(DcMotor.class, "back_left_drive");
        rearRightMotor = hardwareMap.get(DcMotor.class, "back_right_drive");

        waitForStart();
        while(opModeIsActive()){
            double y = -gamepad1.left_stick_y * moveSpeed;
            double x = gamepad1.left_stick_x * strafeSpeed;
            double rx = gamepad1.right_stick_x * turnSpeed;

            if (gamepad1.optionsWasPressed()) imu.resetYaw();
            double heading = 0;

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            frontLeftMotor.setPower((-rotY - rotX - rx) / denom);
            rearLeftMotor.setPower((-rotY + rotX - rx) / denom);
            frontRightMotor.setPower((rotY - rotX - rx) / denom);
            rearRightMotor.setPower((rotY + rotX - rx) / denom);
        }
    }
}
