package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

public class Robot {
    public Intake intake;
    public Robot(HardwareMap hardwareMap){
        intake = new Intake(hardwareMap);
    }
}
