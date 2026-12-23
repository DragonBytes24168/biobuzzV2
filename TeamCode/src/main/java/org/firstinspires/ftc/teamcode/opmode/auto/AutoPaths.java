package org.firstinspires.ftc.teamcode.opmode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoPaths {

    private static final double AUTO_SPEED = 0.35;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(12.3708, 132.2056, 90);
    private final Pose end1 = poseFactory.of(6.8681, 116.9694, -90);

    public Path path1() {
        return Paths.line(start, end1).constant(end1);
    }

    public Pose getStartPose() {
        return start;
    }

    public Pose getEndPose() {
        return end1;
    }
}
