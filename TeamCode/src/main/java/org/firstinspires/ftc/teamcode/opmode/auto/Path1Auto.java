package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Autonomous(name = "Path1 Auto")
public class Path1Auto extends LinearOpMode {

    private Follower follower;
    private AutoPaths paths;
    private Turret turret;

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        turret = new Turret(hardwareMap, true);
        turret.setTargetAngle(0);
        paths = new AutoPaths();
        follower.setPose(paths.getStartPose());

        telemetry.addLine("Place robot at start pose, turret straight ahead, then press PLAY.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        followAndWait(paths.path1());
        follower.hold(paths.getEndPose());

        while (opModeIsActive()) {
            follower.update();
            turret.update();
            idle();
        }
        turret.stop();
    }

    private void followAndWait(Path path) {
        follower.follow(path);
        do {
            follower.update();
            turret.update();
            idle();
        } while (opModeIsActive() && follower.isBusy());
    }
}
