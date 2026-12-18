package org.firstinspires.ftc.teamcode.comp_opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.graphics.Bitmap;
import android.util.Size;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.PathPoints;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.turret.TurretSystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.AutoMode;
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

public class Auto extends LinearOpMode {

    public TurretSystem turretSystem;
    public Follower follower;
    public DcMotor feedMotor;
    public int currentPathIdx = 0;
    boolean paused = false;
    boolean waitingForNewPath = false;
    private long timePaused;
    private double pauseTime = 1000;

    @Override
    public void runOpMode(){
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

                if (Objects.equals(menuExports[5].selection, "Audience")) {
                    Configuration.autoGoal= FieldSide.Audience;
                } else {
                    Configuration.autoGoal = FieldSide.Scoring;
                }
            }
            telemetry.update();
        }
        if (!configurationCompleted) {
            telemetry.addLine("ERR: Configuration not completed. Please rerun the opmode and configure correctly.");
            telemetry.update();
            requestOpModeStop();
        }
        feedMotor = hardwareMap.get(DcMotor.class, "feed_motor");

        waitForStart();
        Localizer localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        Follower follower = Constants.create(hardwareMap, localizer);

        List<Path> paths = new ArrayList<>();

        if(Configuration.alliance == Alliance.Blue){
            if(Configuration.startingPos == StartingPos.LeftOfPark){
                localizer.setPose(PathPoints.blueStartLeftOfPark);
                follower.setPose(PathPoints.blueStartLeftOfPark);

                if(Configuration.autoGoal == FieldSide.Audience){
                    paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueAudienceGoal));
                    paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueAudienceGoal, PathPoints.bluePark));
                }
                else{
                    paths.add(Paths.curve(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartLeftOfPark, PathPoints.blueScoringGoal));
                    paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueScoringGoal, PathPoints.bluePark));
                }
            }
            else{
                localizer.setPose(PathPoints.blueStartRightOfPark);
                follower.setPose(PathPoints.blueStartRightOfPark);
                if(Configuration.autoGoal == FieldSide.Audience){
                    paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoalControlPoint, PathPoints.blueAudienceGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueAudienceGoal));
                    paths.add(Paths.curve(PathPoints.blueAudienceGoal, PathPoints.blueAudienceGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueAudienceGoal, PathPoints.bluePark));
                }
                else{
                    paths.add(Paths.curve(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoalControlPoint, PathPoints.blueScoringGoal).linear(PathPoints.blueStartRightOfPark, PathPoints.blueScoringGoal));
                    paths.add(Paths.curve(PathPoints.blueScoringGoal, PathPoints.blueScoringGoalControlPoint, PathPoints.bluePark).linear(PathPoints.blueScoringGoal, PathPoints.bluePark));
                }
            }
        }
        else{
            if(Configuration.startingPos == StartingPos.LeftOfPark){
                localizer.setPose(PathPoints.redStartLeftOfPark);
                follower.setPose(PathPoints.redStartLeftOfPark);
                if(Configuration.autoGoal == FieldSide.Audience){
                    paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redAudienceGoal));
                    paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, PathPoints.redPark).linear(PathPoints.redAudienceGoal, PathPoints.redPark));
                }
                else{
                    paths.add(Paths.curve(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartLeftOfPark, PathPoints.redScoringGoal));
                    paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, PathPoints.redPark).linear(PathPoints.redScoringGoal, PathPoints.redPark));
                }
            }
            else{

                localizer.setPose(PathPoints.redStartRightOfPark);
                follower.setPose(PathPoints.redStartRightOfPark);
                if(Configuration.autoGoal == FieldSide.Audience){
                    paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoalControlPoint, PathPoints.redAudienceGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redAudienceGoal));
                    paths.add(Paths.curve(PathPoints.redAudienceGoal, PathPoints.redAudienceGoalControlPoint, PathPoints.redPark).linear(PathPoints.redAudienceGoal, PathPoints.redPark));
                }
                else{
                    paths.add(Paths.curve(PathPoints.redStartRightOfPark, PathPoints.redScoringGoalControlPoint, PathPoints.redScoringGoal).linear(PathPoints.redStartRightOfPark, PathPoints.redScoringGoal));
                    paths.add(Paths.curve(PathPoints.redScoringGoal, PathPoints.redScoringGoalControlPoint, PathPoints.redPark).linear(PathPoints.redScoringGoal, PathPoints.redPark));
                }
            }
        }

        Scheduler.reset();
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

        turretSystem = new TurretSystem();
        turretSystem.Initialize(hardwareMap, telemetry, Configuration.aimingMode);
        if (Configuration.autoMode == AutoMode.Disabled) {
            requestOpModeStop();
        }
        schedule(follow(follower, paths.get(0)));



        while(opModeIsActive()){

            follower.update();
            Scheduler.execute();

            List<AprilTagDetection> detections = tagProcessor.getFreshDetections();
            turretSystem.AimTurrets(localizer.pose(), detections);
            turretSystem.ToggleLaunch(localizer.pose(), turretSystem.AutoToggle(detections));

            boolean pathDone = !waitingForNewPath && follower.completion() >= 0.98;

            if (!paused && pathDone && currentPathIdx < Configuration.autoMode.ordinal()) {
                paused = true;
                timePaused = System.currentTimeMillis();
            }
            if (paused && System.currentTimeMillis() - timePaused > pauseTime) {
                paused = false;
                currentPathIdx++;
                schedule(follow(follower, paths.get(currentPathIdx)));
                waitingForNewPath = true;
            }
            if (waitingForNewPath && follower.completion() < 0.5) waitingForNewPath = false;
        }
        Configuration.autoRan = true;
    }
}
