package org.firstinspires.ftc.teamcode.turret;

import static com.pedropathing.utils.Utils.clamp;
import static com.pedropathing.utils.Utils.lerp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.tuning.BotConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Ball;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.DebugAmount;
import org.firstinspires.ftc.teamcode.util.FieldSide;
import org.firstinspires.ftc.teamcode.util.LaunchSolverReturn;
import org.firstinspires.ftc.teamcode.util.TurretAimingMode;
import org.firstinspires.ftc.teamcode.util.TurretStatus;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

public class TurretSystem {
    private static final double INCHES_TO_METERS = 0.0254;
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
    private Ball ballType;
    private double pollenTurretVelocityTarget;
    private double nectarTurretVelocityTarget;


    public void Initialize(HardwareMap hwMap, Telemetry tel, TurretAimingMode aim, Ball type, Pose robotOdo) {

        hardwareMap = hwMap;
        telemetry = tel;

        telemetry.log().add("Turret system init");

        ballType = type;

        telemetry.log().add("Pollen turret init");
        pollenTurretHood = hardwareMap.get(Servo.class, BotConstants.pollenHood);
        pollenTurretDrive = hardwareMap.get(Servo.class, BotConstants.pollenDrive);
        pollenTurretDrivePosition = hardwareMap.get(AnalogInput.class, BotConstants.pollenDriveFB);
        pollenTurretFlywheel = hardwareMap.get(DcMotorEx.class, BotConstants.pollenFlywheel);
        pollenTurretFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenTurretFlywheel.setPower(1);
        pollenTurretFlywheel.setVelocity(0);
        pollenTurretStatus = TurretStatus.READY_TO_FIRE;

        if (type != Ball.Pollen) {
            telemetry.log().add("Nectar turret init");
            nectarTurretDrive = hardwareMap.get(Servo.class, BotConstants.nectarDrive);
            nectarTurretHood = hardwareMap.get(Servo.class, BotConstants.nectarHood);
            nectarTurretDrivePosition = hardwareMap.get(AnalogInput.class, BotConstants.nectarDriveFB);
            nectarTurretFlywheel = hardwareMap.get(DcMotorEx.class, BotConstants.nectarFlywheel);
            nectarTurretFlywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            nectarTurretFlywheel.setPower(1);
            nectarTurretFlywheel.setVelocity(0);
            nectarTurretStatus = TurretStatus.READY_TO_FIRE;
        } else {
            telemetry.log().add("Pollen only mode active. Skipping nectar turret init");
            nectarTurretStatus = TurretStatus.OFF;
        }

        if (Configuration.alliance == Alliance.Blue) {
            currentScorableHiveSide = FieldSide.Scoring;
        } else {
            currentScorableHiveSide = FieldSide.Audience;
        }

        if (robotOdo.y() > 70) {
            currentOdoSide = FieldSide.Scoring;
            if (Configuration.alliance == Alliance.Blue) {
                odoTargetPose = BotConstants.blueScoringHivePose;
            } else {
                odoTargetPose = BotConstants.redScoringHivePose;
            }
        } else {
            currentOdoSide = FieldSide.Audience;
            if (Configuration.alliance == Alliance.Blue) {
                odoTargetPose = BotConstants.blueAudienceHivePose;
            } else {
                odoTargetPose = BotConstants.redAudienceHivePose;
            }
        }

        aimingMode = aim;

    }

    public boolean CheckForFlywheelSpeed() {
        return Math.abs(pollenTurretFlywheel.getVelocity() - pollenTurretVelocityTarget) < 150;
    }

    public int GetFlywheelSpinupPercentage(Ball turret){

        if(turret == Ball.Pollen){
            return pollenTurretVelocityTarget == 0 ? 0 : (int)Math.round(pollenTurretFlywheel.getVelocity() / pollenTurretVelocityTarget);
        }
        else if(turret == Ball.Nectar){
            return nectarTurretVelocityTarget == 0 ? 0 : (int)Math.round(nectarTurretFlywheel.getVelocity() / nectarTurretVelocityTarget);
        }
        else{
            return 0;
        }
    }

    public boolean AutoToggle(List<AprilTagDetection> camData) {
        if (camData != null && !camData.isEmpty()) {
            AprilTagClusterDetection cluster = null;
            for (AprilTagDetection detection : camData) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null && clusterDet.ftcPose != null) {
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
            if (cluster != null && pollenTurretStatus == TurretStatus.READY_TO_FIRE) {
                return Math.abs(cluster.ftcPose.yaw) < 50;
            }
        } else return currentOdoSide == currentScorableHiveSide;
        return false;
    }

    private LaunchSolverReturn LaunchSolver(Pose botPose) {
        double LaunchAngle = 1.12;
        double TX = Math.hypot(odoTargetPose.x() - botPose.x(), odoTargetPose.y() - botPose.y()) * INCHES_TO_METERS;
        double TY = 1.4 - BotConstants.turretHeightFromGround;
        double LaunchVelocity = 0;
        boolean converged = false;
        for (int i = 0; i < 20; i++) {
            LaunchVelocity = (TX / Math.cos(LaunchAngle)) * Math.sqrt(BotConstants.snapBack / (2 * (TX * Math.tan(LaunchAngle) - TY)));

            double xIntersect = TX / (Math.cos(LaunchAngle) * LaunchVelocity);
            double angleOfAttack = Math.atan(Math.tan(LaunchAngle) - ((BotConstants.snapBack * xIntersect) / (Math.cos(LaunchAngle) * LaunchVelocity)));

            if (Double.isFinite(angleOfAttack)) {
                if (angleOfAttack < BotConstants.minAttackAngle) {
                    LaunchAngle -= (BotConstants.minAttackAngle - angleOfAttack) * BotConstants.pConstant * TX;
                } else if (angleOfAttack > BotConstants.maxAttackAngle) {
                    LaunchAngle += (angleOfAttack - BotConstants.maxAttackAngle) * BotConstants.pConstant * TX;
                } else {
                    converged = true;
                    break;
                }
            } else {
                LaunchAngle = (Math.PI / 2d) * ((double) 24 / 25);
            }
        }
        if (converged && Double.isFinite(LaunchVelocity)) {
            double TargetRPM = (60 * LaunchVelocity) / (Math.PI * BotConstants.wheelDiameter);
            if(TargetRPM > 5500){
                return new LaunchSolverReturn(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
            }
            double targetVelocity = (BotConstants.flywheelPPR * TargetRPM) / 60;
            LaunchAngle = Math.toDegrees(LaunchAngle);
            double HoodAngleInverseLerp = (LaunchAngle - BotConstants.pollenHoodMinAngleDeg) / (BotConstants.pollenHoodMaxAngleDeg - BotConstants.pollenHoodMinAngleDeg);

            double HoodTarget = lerp(BotConstants.pollenHoodMin, BotConstants.pollenHoodMax, HoodAngleInverseLerp);
            if (HoodTarget < BotConstants.pollenHoodMax || HoodTarget > BotConstants.pollenHoodMin)
                return new LaunchSolverReturn(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
            return new LaunchSolverReturn(HoodTarget, targetVelocity);
        }
        return new LaunchSolverReturn(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
    }

    public void ToggleLaunch(Pose botPose, boolean launch, boolean launcherInvalidFallback) {
        Pose pollenTurretPose = new Pose(botPose.x() + BotConstants.pollenTurretOffsetFromBot.x() * Math.cos(botPose.heading()) - BotConstants.pollenTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + BotConstants.pollenTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + BotConstants.pollenTurretOffsetFromBot.y() * Math.cos(botPose.heading()));

        LaunchSolverReturn s = LaunchSolver(pollenTurretPose);
        boolean valid = Double.isFinite(s.launcherVelocity);
        telemetry.addData("Launcher valid: ", valid);
        telemetry.addData("Launcher: ", launch);

        if(Configuration.debugAmount == DebugAmount.All){
            telemetry.addData("Fallback active: ", (!valid & launcherInvalidFallback));
            telemetry.addData("Tgt dist: ", botPose.distance(odoTargetPose));
        }

        if(!valid & launcherInvalidFallback & launch){
            pollenTurretFlywheel.setVelocity(-2000);
            pollenTurretHood.setPosition(lerp(0.25, 0, clamp(botPose.distance(odoTargetPose) / BotConstants.maxDistance, BotConstants.pollenHoodMin, BotConstants.pollenHoodMax)));
        }
        else{
            if (valid) pollenTurretHood.setPosition(s.hoodAngle);
            pollenTurretFlywheel.setVelocity(launch && valid ? s.launcherVelocity : 0);
            pollenTurretVelocityTarget = launch && valid ? s.launcherVelocity : 0;
        }
    }

    public void AimTurrets(Pose botPose, List<AprilTagDetection> camData) {

        double pollenSpan = BotConstants.pollenTurretAxonOnePositionVoltage
                - BotConstants.pollenTurretAxonZeroPositionVoltage;
        double nectarSpan = 0;
        double nectarTurretRotDegrees = 0;
        if (ballType != Ball.Pollen) {
            nectarSpan = BotConstants.nectarTurretAxonOnePositionVoltage
                    - BotConstants.nectarTurretAxonZeroPositionVoltage;
            nectarTurretRotDegrees = (nectarTurretDrivePosition.getVoltage() - BotConstants.nectarTurretAxonZeroPositionVoltage) / nectarSpan * 350;
            if (Math.abs((nectarTurretRotDegrees / 350) - (nectarTurretDrive.getPosition())) < BotConstants.launchDrivePositionTolerance) {
                nectarTurretStatus = TurretStatus.READY_TO_FIRE;
            } else {
                nectarTurretStatus = TurretStatus.MOVING_TO_POSITION;
            }
        }

        double pollenTurretRotDegrees = (pollenTurretDrivePosition.getVoltage() - BotConstants.pollenTurretAxonZeroPositionVoltage) / pollenSpan * 350;

        if (Math.abs((pollenTurretRotDegrees / 350) - (pollenTurretDrive.getPosition())) < BotConstants.launchDrivePositionTolerance) {
            pollenTurretStatus = TurretStatus.READY_TO_FIRE;
        } else {
            pollenTurretStatus = TurretStatus.MOVING_TO_POSITION;
        }

        if (botPose.y() > 70) {
            currentOdoSide = FieldSide.Scoring;
            if (Configuration.alliance == Alliance.Blue) {
                odoTargetPose = BotConstants.blueScoringHivePose;
            } else {
                odoTargetPose = BotConstants.redScoringHivePose;
            }
        } else {
            currentOdoSide = FieldSide.Audience;
            if (Configuration.alliance == Alliance.Blue) {
                odoTargetPose = BotConstants.blueAudienceHivePose;
            } else {
                odoTargetPose = BotConstants.redAudienceHivePose;
            }
        }

        double aimNectar = 0;

        if (ballType != Ball.Pollen) {
            Pose nectarTurretPose = new Pose(botPose.x() + BotConstants.nectarTurretOffsetFromBot.x() * Math.cos(botPose.heading()) - BotConstants.nectarTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + BotConstants.nectarTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + BotConstants.nectarTurretOffsetFromBot.y() * Math.cos(botPose.heading()));
            aimNectar = Math.atan2(odoTargetPose.y() - nectarTurretPose.y(), odoTargetPose.x() - nectarTurretPose.x()) - botPose.heading();
        }

        Pose pollenTurretPose = new Pose(botPose.x() + BotConstants.pollenTurretOffsetFromBot.x() * Math.cos(botPose.heading()) - BotConstants.pollenTurretOffsetFromBot.y() * Math.sin(botPose.heading()), botPose.y() + BotConstants.pollenTurretOffsetFromBot.x() * Math.sin(botPose.heading()) + BotConstants.pollenTurretOffsetFromBot.y() * Math.cos(botPose.heading()));

        double aimPollen = Math.atan2(odoTargetPose.y() - pollenTurretPose.y(), odoTargetPose.x() - pollenTurretPose.x()) - botPose.heading();

        if ((System.currentTimeMillis() - lastCamUpdateTime) > BotConstants.camDataExpiryTime || aimingMode == TurretAimingMode.PureOdo) {
            visionOffset = 0;
            double pollenDeg = ((Math.toDegrees(aimPollen) % 360) + 360) % 360;
            pollenTurretDrive.setPosition(clamp(clamp(pollenDeg, 0, BotConstants.axonRotLimit) / 350, BotConstants.pollenMinTurretRot, BotConstants.pollenMaxTurretRot));
            if (ballType != Ball.Pollen) {
                nectarTurretDrive.setPosition(clamp(clamp(Math.toDegrees(aimNectar), 0, BotConstants.axonRotLimit) / 350, BotConstants.nectarMinTurretRot, BotConstants.nectarMaxTurretRot));
            }
        } else {
            if (ballType != Ball.Pollen) {
                double phi = Math.toRadians(pollenTurretRotDegrees + visionOffset);

                double tx = BotConstants.pollenTurretOffsetFromBot.x() + ftcPoseY * Math.cos(phi);
                double ty = BotConstants.pollenTurretOffsetFromBot.y() + ftcPoseY * Math.sin(phi);

                double nectarTurretAngle = Math.atan2(ty - BotConstants.nectarTurretOffsetFromBot.y(), tx - BotConstants.nectarTurretOffsetFromBot.x());

                nectarTurretDrive.setPosition(clamp(clamp(Math.toDegrees(nectarTurretAngle), 0, BotConstants.axonRotLimit) / 350, BotConstants.nectarMinTurretRot, BotConstants.nectarMaxTurretRot));
            }

            double pollenDeg = (((Math.toDegrees(aimPollen) + visionOffset) % 360) + 360) % 360;
            pollenTurretDrive.setPosition(clamp(clamp(pollenDeg, 0, BotConstants.axonRotLimit) / 350, BotConstants.pollenMinTurretRot, BotConstants.pollenMaxTurretRot));

        }

        if (camData != null) {
            AprilTagClusterDetection cluster = null;
            for (AprilTagDetection detection : camData) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null && clusterDet.ftcPose != null) {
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

            if (cluster != null) {
                lastCamUpdateTime = System.currentTimeMillis();
                ftcPoseY = cluster.ftcPose.y;
                if (pollenTurretStatus == TurretStatus.READY_TO_FIRE) {
                    visionOffset += Math.max(-4d, Math.min(4d, BotConstants.cameraErrorInfluence * (-cluster.ftcPose.bearing)));
                    visionOffset = clamp(visionOffset, -30, 30);
                }
            }
        }

    }


}
