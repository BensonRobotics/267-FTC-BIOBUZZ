package org.firstinspires.ftc.teamcode.comp_opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.util.Size;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.Tuning.PathPoints;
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
import org.firstinspires.ftc.teamcode.util.MenuOptionExport;
import org.firstinspires.ftc.teamcode.util.StartingPos;
import org.firstinspires.ftc.teamcode.util.TurretAimingMode;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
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
        ConfigMenu configurator = new ConfigMenu(telemetry);
        boolean configurationCompleted = false;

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
                } else if (Objects.equals(menuExports[2].selection, "Park")) {
                    Configuration.autoMode = AutoMode.Park;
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
                } else if (Objects.equals(menuExports[4].selection, "Extended")) {
                    Configuration.debugAmount = DebugAmount.Extended;
                }
                else {
                    Configuration.debugAmount = DebugAmount.All;
                }

                if (Objects.equals(menuExports[5].selection, "Audience")) {
                    Configuration.autoGoal = FieldSide.Audience;
                } else {
                    Configuration.autoGoal = FieldSide.Scoring;
                }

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
        feedManager = new FeedManager(hardwareMap.get(DcMotor.class, "feed_motor"));
        Localizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        follower = Constants.create(hardwareMap, localizer);


        List<Path> paths = new ArrayList<>();

        if (Configuration.alliance == Alliance.Blue) {
            if (Configuration.startingPos == StartingPos.LeftOfPark) {
                localizer.setPose(PathPoints.blueStartLeftOfPark);
                follower.setPose(PathPoints.blueStartLeftOfPark);

                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoalControlPoint).constant(PathPoints.blueStartLeftOfPark));
                    paths.add(Paths.line(PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).constant(PathPoints.blueStartLeftOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoal));
                        paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueAudienceGoal, PathPoints.bluePark));
                    } else {
                        paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoal));
                        paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueScoringGoal, PathPoints.bluePark));
                    }
                }


            } else {
                localizer.setPose(PathPoints.blueStartRightOfPark);
                follower.setPose(PathPoints.blueStartRightOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoalControlPoint).constant(PathPoints.blueStartRightOfPark));
                    paths.add(Paths.line(PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).constant(PathPoints.blueStartRightOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoal));
                        paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueAudienceGoal, PathPoints.bluePark));
                    } else {
                        paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoal));
                        paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueScoringGoal, PathPoints.bluePark));
                    }
                }
            }
        } else {
            if (Configuration.startingPos == StartingPos.LeftOfPark) {
                localizer.setPose(PathPoints.redStartLeftOfPark);
                follower.setPose(PathPoints.redStartLeftOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoalControlPoint).constant(PathPoints.redStartLeftOfPark));
                    paths.add(Paths.line(PathPoints.redScoringGoalControlPoint, PathPoints.redPark).constant(PathPoints.redStartLeftOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoal));
                        paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, PathPoints.redPark).linear(PathPoints.redAudienceGoal, PathPoints.redPark));
                    } else {
                        paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoal));
                        paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, PathPoints.redPark).linear(PathPoints.redScoringGoal, PathPoints.redPark));
                    }
                }

            } else {

                localizer.setPose(PathPoints.redStartRightOfPark);
                follower.setPose(PathPoints.redStartRightOfPark);
                if(Configuration.autoMode == AutoMode.Park){
                    paths.add(Paths.line(PathPoints.redStartRightOfPark, PathPoints.redScoringGoalControlPoint).constant(PathPoints.redStartRightOfPark));
                    paths.add(Paths.line(PathPoints.redScoringGoalControlPoint, PathPoints.redPark).constant(PathPoints.redStartRightOfPark));
                }
                else{
                    if (Configuration.autoGoal == FieldSide.Audience) {
                        paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoal));
                        paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, PathPoints.redPark).linear(PathPoints.redAudienceGoal, PathPoints.redPark));
                    } else {
                        paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redScoringGoal));
                        paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, PathPoints.redPark).linear(PathPoints.redScoringGoal, PathPoints.redPark));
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

            telemetry.addData("pose", follower.pose());
            telemetry.addData("completion", follower.completion());
            telemetry.addData("target", paths.get(0).endPose());
            follower.update();
            Scheduler.execute();

            List<AprilTagDetection> detections = tagProcessor.getFreshDetections();
            turretSystem.AimTurrets(follower.pose(), detections);

            if(follower.completion() >= 0.98){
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

            if(state == AutoState.WAITING_FOR_GOAL_VIEW){
                if(turretSystem.AutoToggle(detections)){
                    state = AutoState.FLYWHEEL_SPINNING_UP;
                }
            }
            else if(state == AutoState.FLYWHEEL_SPINNING_UP){
                turretSystem.ToggleLaunch(follower.pose(), true, true);
                if(turretSystem.CheckForFlywheelSpeed() & turretSystem.pollenTurretFlywheel.getVelocity() != 0){
                    state = AutoState.FLYWHEEL_AT_SPEED;
                }
            }
            else if(state == AutoState.FLYWHEEL_AT_SPEED){
                feedManager.Throw(false);
                timePaused = System.currentTimeMillis();
                state = AutoState.SHOOTING;
            }
            else if(state == AutoState.SHOOTING){
                if(System.currentTimeMillis() - timePaused > shootTime){
                    if(Configuration.autoMode == AutoMode.JustShoot) state = AutoState.DONE;
                    else state = AutoState.MOVING_TO_PARK;
                    schedule(follow(follower, paths.get(1)));
                    turretSystem.ToggleLaunch(follower.pose(), false, false);
                    feedManager.Stop();
                }
            }
            telemetry.addData("State", state);
            feedManager.Update();
            telemetry.update();
        }
        Configuration.autoRan = true;
        Configuration.endingPos = follower.pose();
        telemetry.update();
        vPortal.close();
    }

}
