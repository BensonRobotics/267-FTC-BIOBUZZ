package org.firstinspires.ftc.teamcode.turret;

import static com.pedropathing.utils.Utils.clamp;
import static com.pedropathing.utils.Utils.lerp;
import static org.firstinspires.ftc.teamcode.util.Wrap.wrap;

import android.graphics.Bitmap;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.FieldSide;
import org.firstinspires.ftc.teamcode.util.Lerp;
import org.firstinspires.ftc.teamcode.util.TurretAimingMode;
import org.firstinspires.ftc.teamcode.util.TurretStatus;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class TurretSystem {
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public DcMotorEx pollenTurretFlywheel;
    public Servo pollenTurretHood;
    public Servo pollenTurretDrive;
    public AnalogInput pollenTurretDrivePosition;
    public DcMotorEx nectarTurretFlywheel;
    public Servo nectarTurretHood;
    public Servo nectarTurretDrive;
    public AnalogInput nectarTurretDrivePosition;
    private long lastCamUpdateTime;
    private double visionOffset = 0;
    private double ftcPoseY = 0;
    private TurretAimingMode aimingMode;
    private FieldSide currentScorableHiveSide;
    private FieldSide currentOdoSide;
    private Pose odoTargetPose;
    private TurretStatus pollenTurretStatus;
    private TurretStatus nectarTurretStatus;



    public void Initialize(HardwareMap hwMap, Telemetry tel, TurretAimingMode aim){
        hardwareMap = hwMap;
        telemetry = tel;

        pollenTurretHood = hardwareMap.get(Servo.class, "pollen_turret_hood");
        pollenTurretDrive = hardwareMap.get(Servo.class, "pollen_turret_servo");
        pollenTurretDrivePosition = hardwareMap.get(AnalogInput.class, "pollen_turret_position");

        nectarTurretDrive = hardwareMap.get(Servo.class, "nectar_turret_servo");
        nectarTurretHood = hardwareMap.get(Servo.class, "nectar_turret_hood");
        nectarTurretDrivePosition = hardwareMap.get(AnalogInput.class, "nectar_turret_position");

        nectarTurretFlywheel = hardwareMap.get(DcMotorEx.class, "nectar_turret_flywheel");
        pollenTurretFlywheel = hardwareMap.get(DcMotorEx.class, "pollen_turret_flywheel");

        pollenTurretFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenTurretFlywheel.setPower(1);
        nectarTurretFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarTurretFlywheel.setPower(1);

        if(Configuration.alliance == Alliance.Blue){
            currentScorableHiveSide = FieldSide.Scoring;
        }
        else{
            currentScorableHiveSide = FieldSide.Audience;
        }

        aimingMode = aim;
        pollenTurretStatus = TurretStatus.READY_TO_FIRE;
        nectarTurretStatus = TurretStatus.READY_TO_FIRE;
    }

    public boolean AutoToggle(List<AprilTagDetection> camData) {
        if (camData != null) {
            AprilTagClusterDetection cluster = null;
            for (AprilTagDetection detection : camData) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null) {
                        boolean correctColor = false;
                        boolean rightSideUp = false;
                        FieldSide clusterSide = FieldSide.Unknown;

                        if (clusterDet.metadata.name.startsWith("R") && Configuration.alliance == Alliance.Red) {
                            correctColor = true;
                        } else if (clusterDet.metadata.name.startsWith("B") && Configuration.alliance == Alliance.Blue) {
                            correctColor = true;
                        }
                        if (Math.abs(clusterDet.ftcPose.roll) < 90) {
                            rightSideUp = true;
                        }
                        if (clusterDet.metadata.name.toLowerCase().contains("audience")) {
                            clusterSide = FieldSide.Audience;
                        } else if (clusterDet.metadata.name.toLowerCase().contains("scoring")) {
                            clusterSide = FieldSide.Scoring;
                        }

                        if (correctColor && rightSideUp) {
                            cluster = clusterDet;
                            currentScorableHiveSide = clusterSide;
                            break;
                        }
                    }
                }
            }
            if(cluster != null){
                return Math.abs(cluster.ftcPose.yaw) < 50;
            }
        }
        return false;
    }

    public void ToggleLaunch(Pose botPose, boolean launch){
        if(currentScorableHiveSide != currentOdoSide){
            nectarTurretFlywheel.setVelocity(0);
            pollenTurretFlywheel.setVelocity(0);
            return;
        }
        double pollenErr = Double.POSITIVE_INFINITY;
        double pollenLaunchAngle = 0;
        double pollenLastLaunchAngle = Double.POSITIVE_INFINITY;
        double pollenTX = Math.sqrt(Math.pow(odoTargetPose.x() - botPose.x(), 2) + Math.pow(odoTargetPose.y() - botPose.y(), 2));
        double pollenTY = 1.4;
        double pollenLaunchVelocity = 0;
        while(pollenErr > 0.05){
            pollenLaunchVelocity = (pollenTX / Math.cos(pollenLaunchAngle)) * Math.sqrt(TurretSystemConfig.snapBack/ (2 * Math.tan(pollenLaunchAngle) * pollenTX - pollenTY));

            double xIntersect = pollenTX / (Math.cos(pollenLaunchAngle) * pollenLaunchVelocity);
            double angleOfAttack = Math.atan(Math.tan(pollenLaunchAngle) - ((TurretSystemConfig.snapBack * xIntersect) / Math.cos(pollenLaunchAngle) * pollenLaunchVelocity));

            double h = angleOfAttack < TurretSystemConfig.minAttackAngle ? pollenLaunchAngle - (TurretSystemConfig.minAttackAngle - angleOfAttack) * TurretSystemConfig.pConstant * pollenTX :pollenLaunchAngle + (angleOfAttack - TurretSystemConfig.maxAttackAngle) * TurretSystemConfig.pConstant * pollenTX;
            if(Double.isFinite(angleOfAttack)){
                pollenLaunchAngle = h;
            }
            else{
                pollenLaunchAngle = (Math.PI / 2d) * ((double) 24 /25);
            }
            pollenErr = Math.abs(pollenLaunchAngle - pollenLastLaunchAngle);
            pollenLastLaunchAngle = pollenLaunchAngle;
        }
        double pollenTargetRPM = (60 * pollenLaunchVelocity) / (Math.PI * TurretSystemConfig.wheelRadius);
        double targetPollenVelocity = (TurretSystemConfig.flywheelPPR * pollenTargetRPM) / 60;
        pollenLaunchAngle = Math.toDegrees(pollenLaunchAngle);
        double pollenHoodAngleInverseLerp = (pollenLaunchAngle - TurretSystemConfig.pollenHoodMinAngleDeg) / TurretSystemConfig.pollenHoodMaxAngleDeg - TurretSystemConfig.pollenHoodMinAngleDeg;
        double pollenHoodTarget = lerp(TurretSystemConfig.pollenHoodMin, TurretSystemConfig.pollenHoodMax, pollenHoodAngleInverseLerp);
        pollenTurretHood.setPosition(pollenHoodTarget);


        double nectarErr = Double.POSITIVE_INFINITY;
        double nectarLaunchAngle = 0;
        double nectarLastLaunchAngle = Double.POSITIVE_INFINITY;
        double nectarTX = Math.sqrt(Math.pow(odoTargetPose.x() - botPose.x(), 2) + Math.pow(odoTargetPose.y() - botPose.y(), 2));
        double nectarTY = 1.4;
        double nectarLaunchVelocity = 0;
        while(nectarErr > 0.05){
            nectarLaunchVelocity = (nectarTX / Math.cos(nectarLaunchAngle)) * Math.sqrt(TurretSystemConfig.snapBack/ (2 * Math.tan(nectarLaunchAngle) * nectarTX - nectarTY));

            double xIntersect = nectarTX / (Math.cos(nectarLaunchAngle) * nectarLaunchVelocity);
            double angleOfAttack = Math.atan(Math.tan(nectarLaunchAngle) - ((TurretSystemConfig.snapBack * xIntersect) / Math.cos(nectarLaunchAngle) * nectarLaunchVelocity));

            double h = angleOfAttack < TurretSystemConfig.minAttackAngle ? nectarLaunchAngle - (TurretSystemConfig.minAttackAngle - angleOfAttack) * TurretSystemConfig.pConstant * nectarTX :nectarLaunchAngle + (angleOfAttack - TurretSystemConfig.maxAttackAngle) * TurretSystemConfig.pConstant * nectarTX;
            if(Double.isFinite(angleOfAttack)){
                nectarLaunchAngle = h;
            }
            else{
                nectarLaunchAngle = (Math.PI / 2d) * ((double) 24 /25);
            }
            nectarErr = Math.abs(nectarLaunchAngle - nectarLastLaunchAngle);
            nectarLastLaunchAngle = nectarLaunchAngle;
        }
        double nectarTargetRPM = (60 * nectarLaunchVelocity) / (Math.PI * TurretSystemConfig.wheelRadius);
        double targetNectarVelocity = (TurretSystemConfig.flywheelPPR * nectarTargetRPM) / 60;
        nectarLaunchAngle = Math.toDegrees(nectarLaunchAngle);
        double nectarHoodAngleInverseLerp = (nectarLaunchAngle - TurretSystemConfig.nectarHoodMinAngleDeg) / TurretSystemConfig.nectarHoodMaxAngleDeg - TurretSystemConfig.nectarHoodMinAngleDeg;
        double nectarHoodTarget = lerp(TurretSystemConfig.nectarHoodMin, TurretSystemConfig.nectarHoodMax, nectarHoodAngleInverseLerp);
        nectarTurretHood.setPosition(nectarHoodTarget);


        if(launch){
            if(pollenTurretStatus == TurretStatus.READY_TO_FIRE){
                pollenTurretFlywheel.setVelocity(targetPollenVelocity);
            }
            if(nectarTurretStatus == TurretStatus.READY_TO_FIRE){
                nectarTurretFlywheel.setVelocity(targetNectarVelocity);
            }
        }
        else{
            pollenTurretFlywheel.setVelocity(0);
            nectarTurretFlywheel.setVelocity(0);
        }
    }

    public void AimTurrets(Pose botPose, List<AprilTagDetection> camData){

        double pollenSpan = TurretSystemConfig.pollenTurretAxonOnePositionVoltage
                - TurretSystemConfig.pollenTurretAxonZeroPositionVoltage;
        double nectarSpan = TurretSystemConfig.pollenTurretAxonOnePositionVoltage
                - TurretSystemConfig.pollenTurretAxonZeroPositionVoltage;

        double pollenTurretRotDegrees = (pollenTurretDrivePosition.getVoltage() - TurretSystemConfig.pollenTurretAxonZeroPositionVoltage) / pollenSpan * 350;
        double nectarTurretRotDegrees = (nectarTurretDrivePosition.getVoltage() - TurretSystemConfig.nectarTurretAxonZeroPositionVoltage) / nectarSpan * 350;

        if(Math.abs((pollenTurretRotDegrees / 350) - (pollenTurretDrive.getPosition())) < TurretSystemConfig.launchDrivePositionTolerance){
            pollenTurretStatus = TurretStatus.READY_TO_FIRE;
        }
        else{
            pollenTurretStatus = TurretStatus.MOVING_TO_POSITION;
        }

        if(Math.abs((nectarTurretRotDegrees / 350) - (nectarTurretDrive.getPosition())) < TurretSystemConfig.launchDrivePositionTolerance){
            nectarTurretStatus = TurretStatus.READY_TO_FIRE;
        }
        else{
            nectarTurretStatus = TurretStatus.MOVING_TO_POSITION;
        }

        if(botPose.y() > 70){
            currentOdoSide = FieldSide.Scoring;
            if(Configuration.alliance == Alliance.Blue){
                odoTargetPose = TurretSystemConfig.blueScoringHivePose;
            }
            else{
                odoTargetPose = TurretSystemConfig.redScoringHivePose;
            }
        }
        else{
            currentOdoSide = FieldSide.Audience;
            if(Configuration.alliance == Alliance.Blue){
                odoTargetPose = TurretSystemConfig.blueAudienceHivePose;
            }
            else{
                odoTargetPose = TurretSystemConfig.redAudienceHivePose;
            }
        }

        Pose pollenTurretPose = new Pose(botPose.x() + TurretSystemConfig.pollenTurretOffsetFromBot.x() * Math.cos(botPose.heading())-TurretSystemConfig.pollenTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + TurretSystemConfig.pollenTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + TurretSystemConfig.pollenTurretOffsetFromBot.y() * Math.cos(botPose.heading()));
        Pose nectarTurretPose = new Pose(botPose.x() + TurretSystemConfig.nectarTurretOffsetFromBot.x() * Math.cos(botPose.heading())-TurretSystemConfig.nectarTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + TurretSystemConfig.nectarTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + TurretSystemConfig.nectarTurretOffsetFromBot.y() * Math.cos(botPose.heading()));

        double aimPollen = Math.atan2(odoTargetPose.y() - pollenTurretPose.y(), odoTargetPose.x() - pollenTurretPose.x()) - botPose.heading();
        double aimNectar = Math.atan2(odoTargetPose.y() - nectarTurretPose.y(), odoTargetPose.x() - nectarTurretPose.x()) - botPose.heading();

        if((System.currentTimeMillis() - lastCamUpdateTime) > TurretSystemConfig.camDataExpiryTime || aimingMode == TurretAimingMode.PureOdo){
            pollenTurretDrive.setPosition(clamp(Math.toDegrees(aimPollen), 0, TurretSystemConfig.axonRotLimit) / 360);
            nectarTurretDrive.setPosition(clamp(Math.toDegrees(aimNectar), 0, TurretSystemConfig.axonRotLimit) / 360);
        }
        else{
            double phi = Math.toRadians(pollenTurretRotDegrees + visionOffset);

            double tx = TurretSystemConfig.pollenTurretOffsetFromBot.x() + ftcPoseY * Math.cos(phi);
            double ty = TurretSystemConfig.pollenTurretOffsetFromBot.y() + ftcPoseY * Math.sin(phi);

            double nectarTurretAngle = Math.atan2(ty - TurretSystemConfig.nectarTurretOffsetFromBot.y(), tx - TurretSystemConfig.nectarTurretOffsetFromBot.x());

            pollenTurretDrive.setPosition(clamp(Math.toDegrees(aimPollen) + visionOffset, 0, TurretSystemConfig.axonRotLimit) / 360);
            nectarTurretDrive.setPosition(clamp(Math.toDegrees(nectarTurretAngle), 0, TurretSystemConfig.axonRotLimit) / 360);
        }


        if(camData != null){
            AprilTagClusterDetection cluster = null;
            for (AprilTagDetection detection : camData) {
                if ( detection instanceof AprilTagClusterDetection)
                {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null) {
                        boolean correctColor = false;
                        boolean rightSideUp = false;
                        FieldSide clusterSide = FieldSide.Unknown;

                        if(clusterDet.metadata.name.startsWith("R") && Configuration.alliance == Alliance.Red){
                            correctColor = true;
                        }
                        else if(clusterDet.metadata.name.startsWith("B") && Configuration.alliance == Alliance.Blue){
                            correctColor = true;
                        }
                        if(Math.abs(clusterDet.ftcPose.roll) < 90){
                            rightSideUp = true;
                        }
                        if(clusterDet.metadata.name.toLowerCase().contains("audience")){
                            clusterSide = FieldSide.Audience;
                        }
                        else if(clusterDet.metadata.name.toLowerCase().contains("scoring")){
                            clusterSide = FieldSide.Scoring;
                        }

                        if(correctColor && rightSideUp){
                            cluster = clusterDet;
                            currentScorableHiveSide = clusterSide;
                            break;
                        }
                    }
                }
            }

            if(cluster != null){
                lastCamUpdateTime = System.currentTimeMillis();
                ftcPoseY = cluster.ftcPose.y;
                visionOffset += Math.max(-4d, Math.min(4d, TurretSystemConfig.cameraErrorInfluence * (-cluster.ftcPose.bearing)));
            }
        }

    }




}
