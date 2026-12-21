package org.firstinspires.ftc.teamcode.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.MenuHandler;
import org.firstinspires.ftc.teamcode.util.MenuOption;
import org.firstinspires.ftc.teamcode.util.MenuOptionExport;

@TeleOp(name = "LM2 Tuner")
public class LM2Tuner extends LinearOpMode {
    DcMotor intake;
    DcMotor feedMotor;
    Servo pollenTurretHood;
    boolean intakeForwards;
    boolean intakeBackwards;
    double intakeSpeed = -1;
    double feedSpeed = -1;
    double hoodMax = 1;
    double hoodMin = 0;
    double driveTarget = 0;
    Servo drive;

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake_motor");
        feedMotor = hardwareMap.get(DcMotor.class, "feed_motor");
        drive = hardwareMap.get(Servo.class, "pollen_turret_servo");
        pollenTurretHood = hardwareMap.get(Servo.class, "pollen_turret_hood");

        feedMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();
        pollenTurretHood.setPosition(0.5);


        MenuHandler menu = new MenuHandler(telemetry, new MenuOption[]
                {
                        new MenuOption("Turret Hood Min", 0.05, 0, 1, 0),
                        new MenuOption("Turret Hood Max", 0.05, 0, 1, 1),
                        new MenuOption("Intake Speed", 0.1, -1, 0, -1),
                        new MenuOption("Feed Speed", 0.1, -1, 0, -1),
                        new MenuOption("Drive Position", 0.05, 0, 1, 0)
                });


        //Main event loop
        while (opModeIsActive()) {

            menu.Redraw();
            if (gamepad1.dpadDownWasPressed()) {
                menu.ChangeSelection(1);
            } else if (gamepad1.dpadUpWasPressed()) {
                menu.ChangeSelection(-1);
            } else if (gamepad1.dpadRightWasPressed()) {
                menu.EditCurrentSelection(1);
            } else if (gamepad1.dpadLeftWasPressed()) {
                menu.EditCurrentSelection(-1);
            }

            MenuOptionExport[] options = menu.ExportSelections();

            hoodMin = options[0].exportedNumber;
            hoodMax = options[1].exportedNumber;
            intakeSpeed = options[2].exportedNumber;
            feedSpeed = options[3].exportedNumber;
            driveTarget = options[4].exportedNumber;

            drive.setPosition(driveTarget);
            telemetry.addData("Selected option: ", menu.GetCurrentSelection());

            if (menu.GetCurrentSelection() == 0) {
                pollenTurretHood.setPosition(hoodMin);
            } else if (menu.GetCurrentSelection() == 1) {
                pollenTurretHood.setPosition(hoodMax);
            }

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
                feedMotor.setPower(feedSpeed);
            } else if (gamepad1.left_trigger_pressed) {
                feedMotor.setPower(-feedSpeed);
            } else {
                feedMotor.setPower(0);
            }

            //Enable/Disable intake system
            if (intakeForwards) {
                intake.setPower(intakeSpeed);
            } else if (intakeBackwards) {
                intake.setPower(-intakeSpeed);
            } else {
                intake.setPower(0);
            }
            telemetry.update();
        }
    }

}
