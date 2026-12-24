package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

public class ConfigMenu {
    MenuHandler menuHandler;
    MenuOptionExport[] menuExports;

    public ConfigMenu(Telemetry telemetry, Gamepad gamepad) {
        menuHandler = new MenuHandler(telemetry, new MenuOption[]{
                new MenuOption("Alliance", new String[]{"Blue", "Red"}),
                new MenuOption("Starting position", new String[]{"Left Of Park", "Right Of Park"}),
                new MenuOption("Auto Mode", new String[]{"Just Shoot", "Shoot Then Park", "Park", "Disabled"}),
                new MenuOption("Auto Goal", new String[]{"Audience", "Scoring"}),
                new MenuOption("Auto park side", new String[]{"Left", "Right"}),
                new MenuOption("Debug", new String[]{"Essential", "Extended", "All"}),
                new MenuOption("Feed Mode", new String[]{"Mixed", "Completely manual"}),
                new MenuOption("Camera targeting mode", new String[]{"Pure Odo", "Camera Nudge"}),

        }, gamepad);
    }

    public boolean Update(Gamepad gamepad1) {
        if (!menuHandler.unlocked) return true;
        if (gamepad1.dpadDownWasPressed()) {
            menuHandler.ChangeSelection(1);
        } else if (gamepad1.dpadUpWasPressed()) {
            menuHandler.ChangeSelection(-1);
        } else if (gamepad1.dpadRightWasPressed()) {
            menuHandler.EditCurrentSelection(1);
        } else if (gamepad1.dpadLeftWasPressed()) {
            menuHandler.EditCurrentSelection(-1);
        }

        //Finish menu and export
        if (gamepad1.startWasPressed()) {
            menuHandler.LockOptions();
            menuExports = menuHandler.ExportSelections();
            ApplyConfig();
            return true;
        }
        menuHandler.Redraw();
        return false;
    }

    public MenuOptionExport[] GetExport() {
        return menuExports;
    }

    public void ApplyConfig(){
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

        if (Objects.equals(menuExports[3].selection, "Audience")) {
            Configuration.autoGoal = FieldSide.Audience;
        } else {
            Configuration.autoGoal = FieldSide.Scoring;
        }

        if (Objects.equals(menuExports[4].selection, "Left")) {
            Configuration.parkingSpot = ParkingSpot.Left;
        } else {
            Configuration.parkingSpot = ParkingSpot.Right;
        }

        if (Objects.equals(menuExports[5].selection, "Essential")) {
            Configuration.debugAmount = DebugAmount.Essential;
        } else if (Objects.equals(menuExports[4].selection, "Extended")) {
            Configuration.debugAmount = DebugAmount.Extended;
        }
        else {
            Configuration.debugAmount = DebugAmount.All;
        }

        if (Objects.equals(menuExports[6].selection, "Mixed")) {
            Configuration.feedMode = FeedMode.MIXED;
        } else {
            Configuration.feedMode = FeedMode.MANUAL;
        }

        if (Objects.equals(menuExports[7].selection, "Pure Odo")) {
            Configuration.aimingMode = TurretAimingMode.PureOdo;
        } else {
            Configuration.aimingMode = TurretAimingMode.CamNudge;
        }
    }
}

