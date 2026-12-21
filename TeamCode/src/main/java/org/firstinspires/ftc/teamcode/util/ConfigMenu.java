package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ConfigMenu {
    MenuHandler menuHandler;
    MenuOptionExport[] menuExports;

    public ConfigMenu(Telemetry telemetry) {
        menuHandler = new MenuHandler(telemetry, new MenuOption[]{
                new MenuOption("Alliance", new String[]{"Blue", "Red"}),
                new MenuOption("Starting position", new String[]{"Left Of Park", "Right Of Park"}),
                new MenuOption("Auto Mode", new String[]{"Just Shoot", "Shoot Then Park", "Park", "Disabled"}),
                new MenuOption("Camera targeting mode", new String[]{"Pure Odo", "Camera Nudge"}),
                new MenuOption("Debug", new String[]{"Essential", "Extended", "All"}),
                new MenuOption("Auto Goal", new String[]{"Audience", "Scoring"})
       });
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
            return true;
        }
        menuHandler.Redraw();
        return false;
    }

    public MenuOptionExport[] GetExport() {
        return menuExports;
    }
}
