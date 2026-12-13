package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class Truman extends LinearOpMode {
    int trumanIdx = 99-12;
    @Override
    public void runOpMode(){

        waitForStart();
        while (opModeIsActive()){
            telemetry.addLine("hello world! " + trumanIdx);
            telemetry.update();
            trumanIdx +=1;
        }
    }

}


