package org.firstinspires.ftc.teamcode.comp_opmodes;

import android.util.Size;

import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.tuning.PathPoints;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.FeedManager;
import org.firstinspires.ftc.teamcode.turret.TurretSystem;
import org.firstinspires.ftc.teamcode.tuning.BotConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Ball;
import org.firstinspires.ftc.teamcode.util.ConfigMenu;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.DebugAmount;
import org.firstinspires.ftc.teamcode.util.FeedMode;
import org.firstinspires.ftc.teamcode.util.StartingPos;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "Comp")
public class TeleOp extends LinearOpMode {
    final double intakeSpeed = -1;
    final double feedSpeed = -1;
    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor rearLeftMotor;
    DcMotor rearRightMotor;
    DcMotor intake;
    DcMotor feedMotor;
    Localizer localizer;
    double headingOffset;
    TurretSystem turretSystem;
    FeedManager feedManager;

    @Override
    public void runOpMode() {
        telemetry.log().add("TeleOp Init starting...");
        telemetry.update();

        if (!Configuration.autoRan) {
            ConfigMenu configurator = new ConfigMenu(telemetry, gamepad1);
            boolean configurationCompleted = false;
            //Handle menu
            while (opModeInInit()) {
                boolean finishedUpdate = configurator.Update(gamepad1);
                if (finishedUpdate) {
                    configurationCompleted = true;
                    telemetry.log().add("Config completed.");
                    telemetry.update();
                    break;
                }
                telemetry.update();
            }
            if (!configurationCompleted) {
                telemetry.log().add("ERR: Configuration not completed. Please rerun the opmode and configure correctly.");
                telemetry.update();
                requestOpModeStop();
                return;
            }
            if (Configuration.alliance == Alliance.Blue) {
                if (Configuration.startingPos == StartingPos.LeftOfPark) {
                    localizer.setPose(PathPoints.blueStartLeftOfPark);
                } else {
                    localizer.setPose(PathPoints.blueStartRightOfPark);
                }
            } else {
                if (Configuration.startingPos == StartingPos.LeftOfPark) {
                    localizer.setPose(PathPoints.redStartLeftOfPark);
                } else {
                    localizer.setPose(PathPoints.redStartRightOfPark);
                }
            }
        }
        else{
            telemetry.log().add("Auto config received");
            telemetry.update();
            localizer.setPose(Configuration.endingPos);
            Configuration.autoRan = false;
        }

        if(Configuration.alliance == Alliance.Blue){
            gamepad1.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        }
        else{
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        telemetry.log().add("Init localizer...");
        telemetry.update();
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);

        telemetry.log().add("Init camera tag processer...");
        telemetry.update();
        AprilTagProcessor tagProcessor = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setLensIntrinsics(557.4335551803805, 555.0023521956682, 320.38429951682235, 254.05760844300556)
                .build();


        telemetry.log().add("Init camera vision portal...");
        telemetry.update();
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
        telemetry.log().add("Setting camera exposure to " + BotConstants.cameraExposureMs + " ms...");
        telemetry.update();
        exposure.setExposure(BotConstants.cameraExposureMs, TimeUnit.MILLISECONDS);
        sleep(20);
        GainControl gain = vPortal.getCameraControl(GainControl.class);
        telemetry.log().add("Setting camera gain to " + BotConstants.cameraGain + "...");
        telemetry.update();
        gain.setGain(BotConstants.cameraGain);
        sleep(20);

        frontLeftMotor = hardwareMap.get(DcMotorEx.class, BotConstants.frontLeftDrive);
        frontRightMotor = hardwareMap.get(DcMotorEx.class, BotConstants.frontRightDrive);
        rearLeftMotor = hardwareMap.get(DcMotorEx.class, BotConstants.rearLeftDrive);
        rearRightMotor = hardwareMap.get(DcMotorEx.class, BotConstants.rearRightDrive);

        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        rearRightMotor.setDirection(DcMotor.Direction.REVERSE);

        intake = hardwareMap.get(DcMotor.class, BotConstants.intake);
        feedMotor = hardwareMap.get(DcMotor.class, BotConstants.feed);
        feedManager = new FeedManager(feedMotor);

        waitForStart();
        localizer.update();
        headingOffset = localizer.pose().heading();

        turretSystem = new TurretSystem();
        turretSystem.Initialize(hardwareMap, telemetry, Configuration.aimingMode, Ball.Pollen, localizer.pose());
        while (opModeIsActive()) {
            if(Configuration.debugAmount == DebugAmount.All){
                double cmdDeg = turretSystem.pollenTurretDrive.getPosition() * 350;
                double fbDeg  = (turretSystem.pollenTurretDrivePosition.getVoltage() - BotConstants.pollenTurretAxonZeroPositionVoltage)
                        / (BotConstants.pollenTurretAxonOnePositionVoltage - BotConstants.pollenTurretAxonZeroPositionVoltage) * 350;

                telemetry.addData("cmd deg", cmdDeg);
                telemetry.addData("feedback deg", fbDeg);
            }

            List<AprilTagDetection> detections = tagProcessor.getFreshDetections();
            if (Configuration.debugAmount == DebugAmount.All && detections != null) {
                telemetry.addData("Detections: ", detections.size());
            }
            if (vPortal.getFps() == 0) {
                telemetry.addLine("WARN: Cam FPS is 0. No new frames. Expect launcher calc issues.");
            }
            if(localizer.pose().x() > 144 || localizer.pose().y() > 144 || localizer.pose().x() < 0 || localizer.pose().y() < 0){
                telemetry.addLine("WARN: localizer reporting outside field bounds. Recalibration required for turret function.");
            }
            localizer.update();

            if (Configuration.debugAmount.ordinal() >= DebugAmount.Extended.ordinal()) {
                telemetry.addData("Odo Position: ", localizer.pose());
            }

            turretSystem.AimTurrets(localizer.pose(), detections);
            turretSystem.ToggleLaunch(localizer.pose(), gamepad1.a, true);



            if(Configuration.feedMode == FeedMode.MIXED && gamepad1.a && turretSystem.CheckForFlywheelSpeed(Ball.Both)){
                feedManager.Throw();
            }
            else if (gamepad1.left_bumper) {
                feedManager.FeedLauncher();
            } else if (gamepad1.right_bumper) {
                feedManager.FeedOut();
            } else {
                feedManager.Stop();
            }

            gamepad1.rumble(turretSystem.GetFlywheelSpinupPercentage(Ball.Pollen), turretSystem.GetFlywheelSpinupPercentage(Ball.Nectar), Gamepad.RUMBLE_DURATION_CONTINUOUS);

            double heading = localizer.pose().heading() - headingOffset;
            double y = gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x;
            double rx = -gamepad1.right_stick_x;

            if (gamepad1.backWasPressed()){
                headingOffset = localizer.pose().heading();
                telemetry.log().add("Drive heading offset reset.");
            }

            if(gamepad1.startWasPressed()){
                telemetry.log().add("Localizer reset requested.");
                if(localizer.pose().distance(PathPoints.blueStartLeftOfPark) < 10 && Math.toDegrees(Math.abs(localizer.pose().heading() - PathPoints.blueStartLeftOfPark.heading())) < 5){
                    localizer.setPose(PathPoints.blueStartLeftOfPark);
                    telemetry.log().add("Localizer reset to blue left park position.");
                }
                else if(localizer.pose().distance(PathPoints.redStartLeftOfPark) < 10 && Math.toDegrees(Math.abs(localizer.pose().heading() - PathPoints.redStartLeftOfPark.heading())) < 5){
                    localizer.setPose(PathPoints.redStartLeftOfPark);
                    telemetry.log().add("Localizer reset to red left park position.");
                }
                else{
                    telemetry.log().add("Localizer unable to be reset. Position/rotation is not close enough to a reset point");
                }
            }

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            frontLeftMotor.setPower(-(rotY + rotX + rx) / denom);
            rearLeftMotor.setPower(-(rotY - rotX + rx) / denom);
            frontRightMotor.setPower(-(rotY - rotX - rx) / denom);
            rearRightMotor.setPower(-(rotY + rotX - rx) / denom);

            if(Configuration.debugAmount == DebugAmount.All){
                telemetry.addData("Front left motor power: ", frontLeftMotor.getPower());
                telemetry.addData("Front right motor power: ", frontRightMotor.getPower());
                telemetry.addData("Rear left motor power: ", rearLeftMotor.getPower());
                telemetry.addData("Rear right motor power: ", rearRightMotor.getPower());
            }



            if (gamepad1.right_trigger_pressed) {
                intake.setPower(intakeSpeed);
            } else if (gamepad1.left_trigger_pressed) {
                intake.setPower(-intakeSpeed);
            } else {
                intake.setPower(0);
            }
            telemetry.update();
        }
        vPortal.close();
        gamepad1.stopRumble();
        gamepad1.setLedColor(0, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
    }
}
