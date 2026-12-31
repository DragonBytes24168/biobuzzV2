package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ConditionSaver;

@Autonomous(name = "Auto")
public class Auto extends OpMode {
    private PinpointLocalizer localizer;

    @Override
    public void init_loop(){
        //RED OR BLUE ALLIANCE?
        if (gamepad1.b){    //RED
            ConditionSaver.isRed=true;
        }
        if (gamepad1.a){      //BLUE
            ConditionSaver.isRed = false;
        }
        ConditionSaver.farHiveUp = !ConditionSaver.isRed;
        telemetry.addData("ALLIANCE", ConditionSaver.isRed ? "RED" : "BLUE");
        telemetry.update();
    }

    @Override
    public void init(){
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
    }
    @Override
    public void loop(){
        localizer.update();
        ConditionSaver.pose = localizer.pose();
    }
}
