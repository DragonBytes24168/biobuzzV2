package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRamp;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.HiveCam;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ConditionSaver;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Targeting;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.ColorSensor;

@TeleOp(name = "Main TeleOp V2.2")

/** CONTROLS:
 * gamepad 1:
 *      dpad down = intake on/off
 * gamepad 2:
 *      right trigger hold = gate open
 */
public class MainTeleOp extends OpMode {
    private PinpointLocalizer localizer;
    ColorSensor colorSensor;
    HiveCam hiveCam;
    Intake intake;
    Gate gate;
    Turret turret;
    FlowerRamp flowerRamp;
    Launcher launcher;
    Targeting targeting;
    Mecanum drive;
    boolean intakeToggle = false;
    boolean rampDownToggle = false;
    boolean launchToggle = false;
    double offsetHeading;
    Pose dynamicTarget;
    ElapsedTime shotTimer = new ElapsedTime();
    boolean shooting = false;
    VoltageSensor battery;

    @Override
    public void init_loop(){
        //RED OR BLUE ALLIANCE?
        if (ConditionSaver.pose == null) {
            if (gamepad1.b) {    //RED
                ConditionSaver.isRed = true;
            }
            if (gamepad1.a) {      //BLUE
                ConditionSaver.isRed = false;
            }
            ConditionSaver.farHiveUp = !ConditionSaver.isRed;
            telemetry.addData("ALLIANCE", ConditionSaver.isRed ? "RED" : "BLUE");
        }
        telemetry.update();
    }

    @Override
    public void init() {
        //SUBSYSTEMS
        intake = new Intake(hardwareMap);
        colorSensor = new ColorSensor(hardwareMap);
        gate = new Gate(hardwareMap);
        turret = new Turret(hardwareMap);
        flowerRamp = new FlowerRamp(hardwareMap);
        hiveCam = new HiveCam(hardwareMap);
        launcher = new Launcher(hardwareMap);

        //DRIVE
        drive = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        telemetry.update();

        //BATTERY
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    @Override
    public void start(){
        offsetHeading = ConditionSaver.isRed ? 0 : Math.PI;
        targeting = new Targeting();
        if (ConditionSaver.pose != null) {
            localizer.setPose(ConditionSaver.pose);
        }
        else {
            localizer.setPose(ConditionSaver.isRed
                    ? new Pose(9, 135, Math.toRadians(270))
                    : new Pose(135, 9, Math.toRadians(90)));
        }
        launcher.setOn(launchToggle);
    }

    @Override
    public void loop() {

        localizer.update();

        //FACE ROBOT FORWARD AND IN CORNER
        if (gamepad1.optionsWasPressed()) {
            if (ConditionSaver.pose == null) {   // auto didn't run
                localizer.setPose(ConditionSaver.isRed
                        ? new Pose(9, 135, Math.toRadians(270))
                        : new Pose(135, 9, Math.toRadians(90)));
                offsetHeading = ConditionSaver.isRed ? 0 : Math.PI;
            } else {                             // auto ran: fix imu reset only
                offsetHeading = -localizer.pose().heading();
            }
        }

        //DRIVE (field centric)
        double speed = gamepad1.left_trigger > 0.3 ? 0.3 : 1.0;
        double forward = -gamepad1.right_stick_y * speed;
        double strafe = -gamepad1.right_stick_x * speed;
        double turn = -gamepad1.left_stick_x * speed;
        DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, localizer.pose().heading(), offsetHeading);
        drive.drive(powers, true);

        //INTAKE
        if (gamepad1.dpadDownWasPressed())
            intakeToggle = !intakeToggle;

        boolean full = colorSensor.isFull();
        boolean jam = intake.jam(battery, shooting);

        //OUTTAKE (hold left bumper), otherwise intake
        if (gamepad1.left_bumper) {
            intake.outtakeOn(true);
        } else {
            intake.intakeOn(intakeToggle, jam || (full && !shooting));
        }

        //GATE
        if (gamepad2.right_trigger_pressed){
            shooting = true;
            shotTimer.reset();
        }
        if (shotTimer.seconds() > 1.5) shooting = false;
        gate.open(shooting);
        //MANUAL TURRET
        turret.manual(true, gamepad2.right_stick_x); //will be disabled

        //AUTOAIM TURRET
        /**
        dynamicTarget = targeting.getDynamicTarget(localizer.pose());
        turret.autoaim(localizer.pose(), dynamicTarget.x(), dynamicTarget.y());
         **/

        //FLOWER RAMP
        if(gamepad2.aWasPressed()){
            rampDownToggle = !rampDownToggle;
        }
        if(rampDownToggle){
            flowerRamp.setPosition(1);
        }else{
            flowerRamp.setPosition(0);
        }

        //HIVECAM
        hiveCam.update(ConditionSaver.isRed);

        //LAUNCHER
        if (gamepad1.dpadUpWasPressed())
            launchToggle = !launchToggle;
        launcher.setOn(launchToggle);
        launcher.update();
    }
    public void stop(){
        hiveCam.close();
    }
}
