package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake {

    DcMotorEx intake;
    double power = 1;
    double AMP_LIMIT;
    double SPEED_LIMIT;
    boolean jammed = false;

    ElapsedTime stallTimer = new ElapsedTime();

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void intakeOn(boolean on, boolean full){
        if (!full && on){
            intake.setPower(power);
        }else{
            intake.setPower(0);
        }
    }

    public void outtakeOn(boolean on){
        if (on){
            intake.setPower(-power);
        }
    }

    public double getAmps(){
        return intake.getCurrent(CurrentUnit.AMPS);
    }
    public double getSpeed(){
        return intake.getVelocity();
    }
    public boolean jam(VoltageSensor battery, boolean shooting){
        double limit = SPEED_LIMIT * battery.getVoltage() / 12.0;
        boolean straining = getAmps() > AMP_LIMIT && Math.abs(getSpeed()) < limit;
        if (!straining) stallTimer.reset();
        if (stallTimer.seconds() > 0.3) jammed = true;
        if (shooting) jammed = false;
        return jammed;
    }
}
