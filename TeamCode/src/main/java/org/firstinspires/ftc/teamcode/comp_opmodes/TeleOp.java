package org.firstinspires.ftc.teamcode.comp_opmodes;

import android.graphics.Bitmap;
import android.util.Size;

import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.TurretSystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.AutoMode;
import org.firstinspires.ftc.teamcode.util.ConfigMenu;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.DebugAmount;
import org.firstinspires.ftc.teamcode.util.MenuOptionExport;
import org.firstinspires.ftc.teamcode.util.StartingPos;
import org.firstinspires.ftc.teamcode.util.TurretAimingMode;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Objects;
import java.util.concurrent.TimeUnit;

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
    double lastCamUpdate = 0;
    @Override
    public void runOpMode(){
        if(!Configuration.autoRan){
            ConfigMenu configurator = new ConfigMenu(telemetry);
            boolean configurationCompleted = false;

            //Handle menu
            while (opModeInInit()) {
                boolean finishedUpdate = configurator.Update(gamepad1);
                if (finishedUpdate) {
                    configurationCompleted = true;
                    MenuOptionExport[] menuExports = configurator.GetExport();
                    Configuration.alliance = Alliance.valueOf(menuExports[0].selection);
                    if (Objects.equals(menuExports[1].selection, "Left Of Park")) {
                        Configuration.startingPos = StartingPos.LeftOfPark;
                    } else {
                        Configuration.startingPos = StartingPos.RightOfPark;
                    }

                    if (Objects.equals(menuExports[2].selection, "Just Shoot")) {
                        Configuration.autoMode = AutoMode.JustShoot;
                    } else if (Objects.equals(menuExports[2].selection, "Shoot Then Park")) {
                        Configuration.autoMode = AutoMode.ShootThenPark;
                    } else {
                        Configuration.autoMode = AutoMode.Disabled;
                    }

                    if (Objects.equals(menuExports[3].selection, "Pure Odo")) {
                        Configuration.aimingMode = TurretAimingMode.PureOdo;
                    } else {
                        Configuration.aimingMode = TurretAimingMode.CamNudge;
                    }

                    if (Objects.equals(menuExports[4].selection, "Essential")) {
                        Configuration.debugAmount = DebugAmount.Essential;
                    }
                    else if(Objects.equals(menuExports[4].selection, "Extended")){
                        Configuration.debugAmount = DebugAmount.Extended;
                    }
                    else {
                        Configuration.debugAmount = DebugAmount.All;
                    }
                }
                telemetry.update();
            }
            if (!configurationCompleted) {
                telemetry.addLine("ERR: Configuration not completed. Please rerun the opmode and configure correctly.");
                telemetry.update();
                requestOpModeStop();
            }
        }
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
        turretSystem.Initialize(hardwareMap, telemetry, Configuration.aimingMode);

        AprilTagProcessor tagProcessor = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setLensIntrinsics(557.4335551803805, 555.0023521956682, 320.38429951682235, 254.05760844300556)
                .build();


        VisionPortal vPortal;
        vPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(tagProcessor)
                .setAutoStopLiveView(false)
                .enableLiveView(true)
                .setAutoStartStreamOnBuild(true)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();

        while (!isStopRequested() && vPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            sleep(20);
        }
        ExposureControl exposure = vPortal.getCameraControl(ExposureControl.class);
        if (exposure.getMode() != ExposureControl.Mode.Manual) {
            exposure.setMode(ExposureControl.Mode.Manual);
            sleep(50);
        }
        exposure.setExposure(6, TimeUnit.MILLISECONDS);
        sleep(20);
        GainControl gain = vPortal.getCameraControl(GainControl.class);
        gain.setGain(50);
        sleep(20);

        waitForStart();
        lastCamUpdate = System.currentTimeMillis();
        while(opModeIsActive()){
            List<AprilTagDetection> detections = tagProcessor.getFreshDetections();
            if(Configuration.debugAmount == DebugAmount.All && detections != null){
                telemetry.addData("Detections: ", detections.size());
            }
            if(detections != null){
                lastCamUpdate = System.currentTimeMillis();
            }

            if(System.currentTimeMillis() - lastCamUpdate > 1000){
                telemetry.addLine("WARN: Last webcam data was updated " + (System.currentTimeMillis() - lastCamUpdate) + " ms ago. Data stale. Expect launcher issues");
            }

            localizer.update();

            if(Configuration.debugAmount == DebugAmount.Extended){
                telemetry.addData("Odo Position: ", localizer.pose());
            }

            turretSystem.AimTurrets(localizer.pose(), detections);
            turretSystem.ToggleLaunch(localizer.pose(), gamepad1.a);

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
