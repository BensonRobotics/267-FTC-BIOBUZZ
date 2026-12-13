package org.firstinspires.ftc.teamcode.comp_opmodes;

import static com.pedropathing.utils.Utils.lerp;
import static com.qualcomm.robotcore.util.Range.clip;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.PollenConfig;
import org.firstinspires.ftc.teamcode.turret.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.AutoMode;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.MenuHandler;
import org.firstinspires.ftc.teamcode.util.MenuOption;
import org.firstinspires.ftc.teamcode.util.StartingPos;
import org.firstinspires.ftc.teamcode.util.TagGroup;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDController;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "Comp")
// Finn is a furry (this is a very important note do not delete)
public class TeleOp extends LinearOpMode {
    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor rearLeftMotor;
    DcMotor rearRightMotor;
    DcMotor intake;
    DcMotor feedMotor;

    DcMotorEx pollenTurretFlywheel;
    DcMotorEx pollenTurretDrive;
    Servo pollenTurretHood;
    Localizer localizer;
    boolean intakeForwards;
    boolean launcherOn;
    boolean intakeBackwards;

    //TODO: tune
    final double intakeSpeed = -0.75;
    final double feedSpeed = -0.8;

    public IMU imu;
    public double powerCompensation;
    Turret pollenTurret;
    @Override
    public void runOpMode() {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        pollenTurretDrive = hardwareMap.get(DcMotorEx.class, "pollen_turret_drive");

        if (Configuration.endingPos != null && Configuration.autoMode != AutoMode.Disabled) {
            telemetry.addLine("Received config from autonomous.");
            telemetry.update();
            localizer.setPose(Configuration.endingPos);
            Configuration.endingPos = null;
        } else {
            telemetry.addLine("Align turrets with markings");
            telemetry.update();
            pollenTurretDrive.setTargetPosition(0);
            //Reset pollen turret drive motor encoder
            pollenTurretDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            pollenTurretDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            pollenTurretDrive.setPower(1);


            if (Configuration.alliance == Alliance.Red) {
                if (Configuration.startingPos == StartingPos.LeftOfPark) {
                    localizer.setPose(Auto.rlpstart);
                } else if (Configuration.startingPos == StartingPos.RightOfPark) {
                    localizer.setPose(Auto.rrpstart);
                }
            } else if (Configuration.alliance == Alliance.Blue) {
                if (Configuration.startingPos == StartingPos.LeftOfPark) {
                    localizer.setPose(Auto.blpstart);
                } else if (Configuration.startingPos == StartingPos.RightOfPark) {
                    localizer.setPose(Auto.brpstart);
                }
            }

        }

        pollenTurret = PollenConfig.CreateConfig(hardwareMap, telemetry);
        pollenTurret.Initialize();
        VoltageSensor ControlHubVoltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        //Initialize drive motors
        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "fl_motor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "fr_motor");
        rearLeftMotor = hardwareMap.get(DcMotorEx.class, "rl_motor");
        rearRightMotor = hardwareMap.get(DcMotorEx.class, "rr_motor");

        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        rearRightMotor.setDirection(DcMotor.Direction.REVERSE);

        //Initialize intake system
        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        feedMotor = hardwareMap.get(DcMotor.class, "feed_motor");

        //Initialize pollen turret system
        pollenTurretFlywheel = hardwareMap.get(DcMotorEx.class, "pollen_launcher");
        pollenTurretHood = hardwareMap.get(Servo.class, "pollen_hood");


        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.LEFT));
        imu.initialize(parameters);
        imu.resetYaw();


        waitForStart();

        //Predefine pollen hood position
        pollenTurretHood.setPosition(0.5);

        //Main event loop
        while (opModeIsActive()) {
            //dashboard.updateConfig();
            powerCompensation = 13 / ControlHubVoltageSensor.getVoltage();

            localizer.update();
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            if (gamepad1.optionsWasPressed()) imu.resetYaw();
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            frontLeftMotor.setPower((rotY + rotX + rx) / denom);
            rearLeftMotor.setPower((rotY - rotX + rx) / denom);
            frontRightMotor.setPower((rotY - rotX - rx) / denom);
            rearRightMotor.setPower((rotY + rotX - rx) / denom);

            launcherOn = gamepad1.b;
            pollenTurret.FindTag(launcherOn, heading);


            //Toggle intake
            if (gamepad1.right_bumper) {

                intakeForwards = true;
                intakeBackwards = false;
            } else {
                intakeForwards = false;
            }

            if (gamepad1.left_bumper) {
                intakeBackwards = true;
                intakeForwards = false;
            } else {
                intakeBackwards = false;
            }

            if (gamepad1.right_trigger_pressed) {
                feedMotor.setPower(feedSpeed * powerCompensation);
            } else if (gamepad1.left_trigger_pressed) {
                feedMotor.setPower(-feedSpeed * powerCompensation);
            } else {
                feedMotor.setPower(0);
            }

            //Enable/Disable intake system
            if (intakeForwards) {
                intake.setPower(intakeSpeed * powerCompensation);
            } else if (intakeBackwards) {
                intake.setPower(-intakeSpeed * powerCompensation);
            } else {
                intake.setPower(0);
            }

            telemetry.addLine("Pose: " + localizer.pose().x() + ", " + localizer.pose().y() + ", " + Math.toDegrees(localizer.pose().heading()));
            telemetry.update();
        }
    }

    public double Interpolate(double min, double max, double in) {
        return min + in * (max - in);
    }

    public static double calculateDistance(double x, double y, double z) {
        return Math.sqrt(Math.pow(x, 2) + Math.pow(y, 2) + Math.pow(z, 2));
    }
}
