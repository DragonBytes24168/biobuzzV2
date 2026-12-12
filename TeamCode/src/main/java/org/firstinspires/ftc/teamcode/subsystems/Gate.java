package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Gate {
    public Servo gate;
    public Gate(HardwareMap hardwareMap){
        gate = hardwareMap.get(Servo.class, "gate");
    }
    public void setGate(boolean block){
        if(block) gate.setPosition(0.2);
        else gate.setPosition(0.45);
    }
}
