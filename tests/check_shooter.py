"""Compile and exercise shooter behavior with SDK test doubles (not an Android build)."""
from pathlib import Path
import subprocess, tempfile
root = Path(__file__).resolve().parents[1]
stubs = {
'com/acmerobotics/dashboard/config/Config.java': 'package com.acmerobotics.dashboard.config; public @interface Config {}',
'com/qualcomm/robotcore/hardware/DcMotorSimple.java': 'package com.qualcomm.robotcore.hardware; public interface DcMotorSimple { enum Direction { FORWARD, REVERSE } }',
'com/qualcomm/robotcore/hardware/DcMotor.java': 'package com.qualcomm.robotcore.hardware; public interface DcMotor { enum RunMode { RUN_USING_ENCODER, RUN_WITHOUT_ENCODER } enum ZeroPowerBehavior { FLOAT } void setPower(double p); void setMode(RunMode m); void setDirection(DcMotorSimple.Direction d); }',
'com/qualcomm/robotcore/hardware/PIDFCoefficients.java': 'package com.qualcomm.robotcore.hardware; public class PIDFCoefficients { public double p,i,d,f; public PIDFCoefficients(double a,double b,double c,double e){p=a;i=b;d=c;f=e;} }',
'com/qualcomm/robotcore/hardware/DcMotorEx.java': '''package com.qualcomm.robotcore.hardware;
public class DcMotorEx implements DcMotor {
 public RunMode mode; public DcMotorSimple.Direction direction; public double velocity, target, power; public PIDFCoefficients pid = new PIDFCoefficients(1,2,3,4);
 public void setPower(double v){power=v; if(v==0)target=0;}
 public void setVelocity(double v){target=v;} public double getVelocity(){return velocity;}
 public void setDirection(DcMotorSimple.Direction d){direction=d;} public void setMode(RunMode m){mode=m;}
 public void setZeroPowerBehavior(ZeroPowerBehavior b){}
 public PIDFCoefficients getPIDFCoefficients(RunMode m){return pid;}
 public void setPIDFCoefficients(RunMode m,PIDFCoefficients p){pid=p;}
 public void setVelocityPIDFCoefficients(double p,double i,double d,double f){pid=new PIDFCoefficients(p,i,d,f);}
}''',
'com/qualcomm/robotcore/hardware/CRServo.java': 'package com.qualcomm.robotcore.hardware; public class CRServo { public double power; public void setPower(double p){power=p;} }',
'com/qualcomm/robotcore/hardware/VoltageSensor.java': 'package com.qualcomm.robotcore.hardware; public class VoltageSensor { public double getVoltage(){return 12;} }',
'com/qualcomm/robotcore/hardware/HardwareMap.java': '''package com.qualcomm.robotcore.hardware;
public class HardwareMap {
 public java.util.Map<String,Object> devices=new java.util.HashMap<>();
 public java.util.List<VoltageSensor> voltageSensor=new java.util.ArrayList<>();
 public <T> T get(Class<T> c,String n){ if(!devices.containsKey(n))throw new IllegalArgumentException(n); return c.cast(devices.get(n)); }
}''',
'org/firstinspires/ftc/robotcore/external/Telemetry.java': 'package org.firstinspires.ftc.robotcore.external; public class Telemetry { public void addData(String c,Object o){} public void addData(String c,String f,Object... o){} public void update(){} }',
'com/qualcomm/robotcore/eventloop/opmode/TeleOp.java': 'package com.qualcomm.robotcore.eventloop.opmode; public @interface TeleOp { String name(); }',
'com/qualcomm/robotcore/hardware/Gamepad.java': 'package com.qualcomm.robotcore.hardware; public class Gamepad { public boolean left_bumper,right_bumper,y; }',
'com/qualcomm/robotcore/eventloop/opmode/OpMode.java': 'package com.qualcomm.robotcore.eventloop.opmode; import com.qualcomm.robotcore.hardware.*; import org.firstinspires.ftc.robotcore.external.Telemetry;\npublic abstract class OpMode { public HardwareMap hardwareMap; public Gamepad gamepad1=new Gamepad(); public Telemetry telemetry=new Telemetry(); public abstract void init(); public abstract void loop(); public void stop(){} }',
'com/pedropathing/follower/Follower.java': 'package com.pedropathing.follower; public class Follower {}',
'com/pedropathing/math/Pose.java': 'package com.pedropathing.math; public class Pose {}',
'org/firstinspires/ftc/teamcode/pedro/Constants.java': 'package org.firstinspires.ftc.teamcode.pedro; public class Constants {}',
'org/firstinspires/ftc/teamcode/subsystems/Intake.java': 'package org.firstinspires.ftc.teamcode.subsystems; import com.qualcomm.robotcore.hardware.HardwareMap;\npublic class Intake { public static boolean on; public Intake(HardwareMap m){} public void setOn(boolean b){on=b;} public void stop(){on=false;} }',
'org/firstinspires/ftc/teamcode/subsystems/Turret.java': 'package org.firstinspires.ftc.teamcode.subsystems; import com.qualcomm.robotcore.hardware.HardwareMap;\npublic class Turret { public Turret(HardwareMap m){} public double getAngle(){return 0;} public double getTargetAngle(){return 0;} public boolean atTarget(){return true;} }',
'ShooterCheck.java': '''import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
public class ShooterCheck {
 static void check(boolean b,String s){if(!b)throw new AssertionError(s);}
 static void near(double a,double b){check(Math.abs(a-b)<0.001,a+" != "+b);}
 static void checkTeleOp() {
  HardwareMap map=new HardwareMap(); DcMotorEx top=new DcMotorEx(),bottom=new DcMotorEx();
  map.devices.put("launchTop",top); map.devices.put("launchBottom",bottom);
  ShooterConstants.usePidfInMainTeleOp=false; ShooterConstants.hardwareConfirmed=false;
  top.mode=DcMotor.RunMode.RUN_USING_ENCODER; bottom.mode=top.mode;
  org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp original=new org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp();
  original.hardwareMap=map; original.init();
  check(top.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER && bottom.mode==top.mode,"original mode restored after PIDF test");
  check(top.direction==DcMotorSimple.Direction.FORWARD && bottom.direction==DcMotorSimple.Direction.REVERSE,"original motor directions preserved");
  original.gamepad1.left_bumper=true; original.gamepad1.right_bumper=true; original.loop();
  near(top.power,0.65); near(bottom.power,0.65); check(Intake.on,"right bumper still controls intake");
  ShooterConstants.usePidfInMainTeleOp=true; original.loop(); near(top.power,0.65); // Selection locked until re-init.
  original.gamepad1.left_bumper=false; original.gamepad1.right_bumper=false; original.loop();
  near(top.power,0); near(bottom.power,0); check(!Intake.on,"intake release unchanged");
  original.gamepad1.left_bumper=true; original.loop(); original.stop(); near(top.power,0); near(bottom.power,0);
  ShooterConstants.hardwareConfirmed=true; ShooterConstants.ticksPerMotorRevolution=28;
  ShooterConstants.maxMotorRPM=5000; ShooterConstants.maxRollerRPM=5000; ShooterConstants.targetRollerRPM=3000;
  org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp pidf=new org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp();
  pidf.hardwareMap=map; pidf.init(); pidf.gamepad1.left_bumper=true; pidf.loop();
  check(top.mode==DcMotor.RunMode.RUN_USING_ENCODER && bottom.mode==top.mode,"PIDF selected");
  near(top.target,1400); near(bottom.target,1400); near(top.power,0); // No original power loop competes.
  pidf.stop(); near(top.target,0); near(bottom.target,0);
  ShooterConstants.hardwareConfirmed=false;
  org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp invalid=new org.firstinspires.ftc.teamcode.opmode.teleop.MainTeleOp();
  invalid.hardwareMap=map; invalid.init(); invalid.gamepad1.left_bumper=true; invalid.loop();
  near(top.target,0); near(bottom.target,0); near(top.power,0); near(bottom.power,0); // No silent fallback on configuration error.
  ShooterConstants.usePidfInMainTeleOp=false; ShooterConstants.targetRollerRPM=0;
 }
 public static void main(String[] args)throws Exception {
  checkTeleOp();
  near(ShooterVelocityController.rollerSurfaceSpeedMps(6000),23.938936);
  near(ShooterVelocityController.rollerSurfaceSpeedMps(3000),11.969468);
  near(ShooterVelocityController.rollerSurfaceSpeedMps(0),0);
  ShooterConstants.rollerDiameterMm=0;
  check(Double.isNaN(ShooterVelocityController.rollerSurfaceSpeedMps(6000)),"unknown diameter must not report a rim speed");
  ShooterConstants.rollerDiameterMm=76.2;
  check(Double.isNaN(ShooterVelocityController.rollerSurfaceSpeedMps(Double.NaN)),"invalid speed");
  HardwareMap map=new HardwareMap(); DcMotorEx u=new DcMotorEx(), v=new DcMotorEx(); CRServo f=new CRServo();
  map.devices.put("launchTop",u); map.devices.put("launchBottom",v); map.devices.put("feeder",f);
  ShooterVelocityController invalid=new ShooterVelocityController(map); invalid.setLauncher(true); check(!invalid.isLauncherOn(),"unknown hardware blocked");
  ShooterConstants.hardwareConfirmed=true; ShooterConstants.motorName="launchTop";
  ShooterConstants.ticksPerMotorRevolution=28; // Synthetic test fixture, not robot calibration.
  ShooterConstants.rollerRevolutionsPerMotorRevolution=0.5;
  ShooterConstants.maxMotorRPM=5000;
  ShooterConstants.maxRollerRPM=2500;
  ShooterConstants.targetRollerRPM=1000;
  ShooterConstants.stabilizationMs=10;
  ShooterVelocityController s=new ShooterVelocityController(map); s.attachFeeder(new Feeder(map));
  check(s.getFault().isEmpty(),s.getFault()); near(u.pid.p,1);
  s.setLauncher(true); s.update(); near(u.target,2000*28.0/60); near(v.target,u.target);
  check(!s.isReady(),"zero speed cannot be ready");
  u.velocity=u.target; v.velocity=v.target; s.update(); check(!s.isReady(),"hold required");
  Thread.sleep(20); s.update(); check(s.isReady(),"both shaft motors stable");
  v.velocity=0; s.update(); check(!s.isReady(),"one motor cannot satisfy readiness");
  u.velocity=u.target*1.2; v.velocity=v.target*0.8; s.update(); check(!s.isReady(),"average must not hide disagreement");
  u.velocity=u.target; v.velocity=v.target; s.update(); Thread.sleep(20); s.update();
  near(s.getActualRollerRPM(),1000); near(s.getActualMotorRPM(),2000);
  check(!s.requestShot(),"feed disabled");
  ShooterConstants.feedingEnabled=true; ShooterConstants.feedPulseMs=100; ShooterConstants.feedTimeoutMs=1000;
  check(s.requestShot(),"queue"); check(!s.requestShot(),"no overlap"); s.update(); check(f.power!=0,"feeding");
  u.velocity*=0.5; s.update(); check(f.power==0,"drop stops feed"); check(!s.isReady(),"drop clears ready");
  u.velocity=u.target; v.velocity=v.target; s.update(); Thread.sleep(20); s.update(); check(s.isReady(),"recovered"); check(s.getRecoveryMs()>=10,"recovery measured");
  s.requestShot(); s.update(); Thread.sleep(120); s.update();
  check(s.getState()==ShooterVelocityController.State.RECOVERING,"pulse completion must stabilize afresh");
  s.setRollerRPM(1100); s.update(); check(!s.isReady(),"target change resets readiness");
  ShooterConstants.overridePIDF=true; ShooterConstants.p=7; s.applyPIDF(); near(u.pid.p,7); near(v.pid.p,7);
  ShooterConstants.overridePIDF=false; s.applyPIDF(); near(u.pid.p,1);
  s.setRollerRPM(Double.NaN); check(!s.getFault().isEmpty(),"invalid target faults"); near(u.target,0); near(v.target,0); near(f.power,0);
  HardwareMap oneMotor=new HardwareMap(); oneMotor.devices.put("launchTop",u);
  ShooterVelocityController missingSecond=new ShooterVelocityController(oneMotor); check(!missingSecond.getFault().isEmpty(),"missing second motor faults"); near(u.target,0);
  HardwareMap sameMotor=new HardwareMap(); sameMotor.devices.put("launchTop",u); sameMotor.devices.put("launchBottom",u);
  ShooterVelocityController duplicate=new ShooterVelocityController(sameMotor); check(!duplicate.getFault().isEmpty(),"duplicate motor mapping rejected");
  ShooterVelocityController missing=new ShooterVelocityController(new HardwareMap()); check(!missing.getFault().isEmpty(),"missing hardware handled");
  ShooterConstants.stabilizationMs=0; ShooterConstants.feedPulseMs=1; ShooterConstants.feedTimeoutMs=2;
  ShooterVelocityController timeout=new ShooterVelocityController(map); timeout.attachFeeder(new Feeder(map)); timeout.setLauncher(true); timeout.update();
  u.velocity=u.target; v.velocity=v.target; timeout.update(); timeout.requestShot(); timeout.update(); Thread.sleep(10); timeout.update();
  check(!timeout.getFault().isEmpty(),"feed watchdog faults after loop stall"); near(f.power,0);
  ShooterConstants.rollerRevolutionsPerMotorRevolution=1;
  ShooterConstants.maxMotorRPM=6000; ShooterConstants.maxRollerRPM=6000;
  ShooterConstants.targetRollerRPM=6000;
  ShooterVelocityController direct=new ShooterVelocityController(map); direct.setLauncher(true); direct.update();
  near(u.target,2800); near(v.target,2800); // 6000 / 60 * 28, direct drive; not a gain calculation.
  direct.setRollerRPM(6001); check(!direct.getFault().isEmpty(),"operating limit enforced"); near(u.target,0); near(v.target,0);
  ShooterConstants.maxRollerRPM=12000; ShooterConstants.rollerRevolutionsPerMotorRevolution=0.5;
  ShooterConstants.targetRollerRPM=4000; ShooterVelocityController overMotorLimit=new ShooterVelocityController(map);
  check(!overMotorLimit.getFault().isEmpty(),"ratio cannot bypass motor limit");
  System.out.println("PASS: Main TeleOp compatibility/selection/stop, conversion, defaults, readiness, recovery, pulse gating, PIDF restore, limits, missing hardware, timeout, stop");
 }
}'''
}
def run_checks():
    with tempfile.TemporaryDirectory(prefix='shooter-check-') as temp:
     t=Path(temp)
     for name,source in stubs.items():
      p=t/name; p.parent.mkdir(parents=True,exist_ok=True); p.write_text(source)
     sources=list(t.rglob('*.java'))
     sources += [root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems'/f'{n}.java' for n in ['ShooterVelocityController','Feeder','Launcher']]
     sources.append(root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/constants/ShooterConstants.java')
     sources.append(root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/teleop/MainTeleOp.java')
     subprocess.run(['javac','-d',str(t/'classes')]+list(map(str,sources)),check=True)
     subprocess.run(['java','-cp',str(t/'classes'),'ShooterCheck'],check=True)


if __name__ == "__main__":
    run_checks()
