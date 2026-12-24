package org.firstinspires.ftc.teamcode.comp_opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.util.Size;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.tuning.BotConstants;
import org.firstinspires.ftc.teamcode.tuning.PathPoints;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.FeedManager;
import org.firstinspires.ftc.teamcode.turret.TurretSystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.AutoMode;
import org.firstinspires.ftc.teamcode.util.AutoState;
import org.firstinspires.ftc.teamcode.util.Ball;
import org.firstinspires.ftc.teamcode.util.ConfigMenu;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.DebugAmount;
import org.firstinspires.ftc.teamcode.util.FieldSide;
import org.firstinspires.ftc.teamcode.util.ParkingSpot;
import org.firstinspires.ftc.teamcode.util.StartingPos;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "Auto", preselectTeleOp = "TeleOp", group = "Comp")
public class Auto extends LinearOpMode {

    public TurretSystem turretSystem;
    public Follower follower;
    private long timePaused;
    private final double shootTime = 5000;
    private FeedManager feedManager;
    private AutoState state;

    @Override
    public void runOpMode() {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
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
            telemetry.addLine("ERR: Configuration not completed. Please rerun the opmode and configure correctly.");
            telemetry.update();
            requestOpModeStop();
            return;
        }

        if(Configuration.alliance == Alliance.Blue){
            gamepad1.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        }
        else{
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }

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

        feedManager = new FeedManager(hardwareMap.get(DcMotor.class, BotConstants.feed));
        Localizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        follower = Constants.create(hardwareMap, localizer);


        List<Path> paths = new ArrayList<>();

        telemetry.log().add("Building path...");
        
        Pose park;
        if(Configuration.alliance == Alliance.Blue){
            if(Configuration.parkingSpot == ParkingSpot.Left){
                park = PathPoints.blueParkLeft;
            }
            else{
                park = PathPoints.blueParkRight;
            }
        }
        else{
            if(Configuration.parkingSpot == ParkingSpot.Left){
                park = PathPoints.redParkLeft;
            }
            else{
                park = PathPoints.redParkRight;
            }
        }
        
        if (Configuration.alliance == Alliance.Blue) {
            if (Configuration.startingPos == StartingPos.LeftOfPark) {
                localizer.setPose(PathPoints.blueStartLeftOfPark);
                follower.setPose(PathPoints.blueStartLeftOfPark);

                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoalControlPoint).constant(PathPoints.blueStartLeftOfPark));
                    paths.add(Paths.line(PathPoints.blueAudienceGoalControlPoint, park).constant(PathPoints.blueStartLeftOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoal));
                        paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, park).linear(PathPoints.blueAudienceGoal, park));
                    } else {
                        paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoal));
                        paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, park).linear(PathPoints.blueScoringGoal, park));
                    }
                }


            } else {
                localizer.setPose(PathPoints.blueStartRightOfPark);
                follower.setPose(PathPoints.blueStartRightOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoalControlPoint).constant(PathPoints.blueStartRightOfPark));
                    paths.add(Paths.line(PathPoints.blueAudienceGoalControlPoint, park).constant(PathPoints.blueStartRightOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoal));
                        paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, park).linear(PathPoints.blueAudienceGoal, park));
                    } else {
                        paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoal));
                        paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, park).linear(PathPoints.blueScoringGoal, park));
                    }
                }
            }
        } else {
            if (Configuration.startingPos == StartingPos.LeftOfPark) {
                localizer.setPose(PathPoints.redStartLeftOfPark);
                follower.setPose(PathPoints.redStartLeftOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoalControlPoint).constant(PathPoints.redStartLeftOfPark));
                    paths.add(Paths.line(PathPoints.redScoringGoalControlPoint, park).constant(PathPoints.redStartLeftOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoal));
                        paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, park).linear(PathPoints.redAudienceGoal, park));
                    } else {
                        paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoal));
                        paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, park).linear(PathPoints.redScoringGoal, park));
                    }
                }

            } else {

                localizer.setPose(PathPoints.redStartRightOfPark);
                follower.setPose(PathPoints.redStartRightOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.redStartRightOfPark, PathPoints.redScoringGoalControlPoint).constant(PathPoints.redStartRightOfPark));
                    paths.add(Paths.line(PathPoints.redScoringGoalControlPoint, park).constant(PathPoints.redStartRightOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoal));
                        paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, park).linear(PathPoints.redAudienceGoal, park));
                    } else {
                        paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redScoringGoal));
                        paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, park).linear(PathPoints.redScoringGoal, park));
                    }
                }

            }
        }

        Scheduler.reset();

        waitForStart();
        state = AutoState.MOVING_TO_SHOOT;
        follower.update();
        turretSystem = new TurretSystem();
        turretSystem.Initialize(hardwareMap, telemetry, Configuration.aimingMode, Ball.Pollen, follower.pose());
        if (Configuration.autoMode == AutoMode.Disabled) {
            requestOpModeStop();
        }
        schedule(follow(follower, paths.get(0)));


        while (opModeIsActive()) {

            if(Configuration.debugAmount.ordinal() >= DebugAmount.Extended.ordinal()){
                telemetry.addData("pose", follower.pose());
                telemetry.addData("completion", follower.completion());
                telemetry.addData("target", paths.get(0).endPose());
            }

            follower.update();
            Scheduler.execute();

            List<AprilTagDetection> detections = tagProcessor.getFreshDetections();
            turretSystem.AimTurrets(follower.pose(), detections);

            if(follower.completion() >= 0.98 && state != AutoState.DONE){
                telemetry.log().add("Path completed.");
                if(Configuration.autoMode == AutoMode.Park && state == AutoState.MOVING_TO_SHOOT){
                    state = AutoState.MOVING_TO_PARK;
                    schedule(follow(follower, paths.get(1)));
                }
                if(Configuration.autoMode != AutoMode.Park && state == AutoState.MOVING_TO_SHOOT){
                    state = AutoState.WAITING_FOR_GOAL_VIEW;
                }
                else if(state == AutoState.MOVING_TO_PARK){
                    state = AutoState.DONE;
                }
            }

            switch (state){
                case WAITING_FOR_GOAL_VIEW:
                    if(turretSystem.AutoToggle(detections)){
                        state = AutoState.FLYWHEEL_SPINNING_UP;
                    }
                    break;
                case FLYWHEEL_SPINNING_UP:
                    turretSystem.ToggleLaunch(follower.pose(), true, true);
                    if(turretSystem.CheckForFlywheelSpeed(BotConstants.turretType) & turretSystem.pollenTurretFlywheel.getVelocity() != 0){
                        state = AutoState.FLYWHEEL_AT_SPEED;
                    }
                    break;
                case FLYWHEEL_AT_SPEED:
                    feedManager.Throw();
                    timePaused = System.currentTimeMillis();
                    state = AutoState.SHOOTING;
                    break;
                case SHOOTING:
                    if(System.currentTimeMillis() - timePaused > shootTime){
                        state = Configuration.autoMode == AutoMode.JustShoot ? AutoState.DONE : AutoState.MOVING_TO_PARK;
                        schedule(follow(follower, paths.get(1)));
                        turretSystem.ToggleLaunch(follower.pose(), false, false);
                        feedManager.Stop();
                    }
                    break;
            }
            telemetry.addData("State: ", state);
            feedManager.Update();
            telemetry.update();
        }
        Configuration.autoRan = true;
        Configuration.endingPos = follower.pose();
        telemetry.update();
        vPortal.close();
        gamepad1.setLedColor(0, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
    }

}
