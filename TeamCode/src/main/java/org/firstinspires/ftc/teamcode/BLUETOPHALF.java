package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;



import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name="BLUETOPHALF", group="Robot")
public class BLUETOPHALF extends OpMode {
    private Follower follower;
    private Intake intake;

    private AutoActions actions;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    //---------------- POSES ----------------
    private final Pose start = poseFactory.of(85.75, 133.75, 270);
    private final Pose path1 = poseFactory.of(111.75, 93.75, 0);
    private final Pose path1Control1 = poseFactory.of(113.75, 120.75, 0);
    private final Pose point2Start = poseFactory.of(111.75, 93.75, 0);
    private final Pose point2 = poseFactory.of(126.1, 93.75, 0);
    private final Pose point3Start = poseFactory.of(126.1, 93.75, 0);
    private final Pose point3 = poseFactory.of(111.75, 93.75, 0);
    private final Pose point4Start = poseFactory.of(111.75, 93.75, 0);
    private final Pose point4 = poseFactory.of(101.75, 34.75, 90);
    private final Pose point4Control1 = poseFactory.of(126.75, 53.75, 0);
    private final Pose point5Start = poseFactory.of(101.75, 34.75, 90);
    private final Pose point5 = poseFactory.of(81.75, 7.75, 90);
    private final Pose point5Control1 = poseFactory.of(79.75, 37.75, 0);
    private final Pose point6Start = poseFactory.of(81.75, 7.75, 90);
    private final Pose point6 = poseFactory.of(131.75, 46.75, 180);
    private final Pose point6Control1 = poseFactory.of(107.75, 54.75, 0);
    // ---------------- PATHS ----------------
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }
    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }
    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }


    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    // ---------------- COMMANDS ----------------

    // Does nothing for `ms` milliseconds, then moves on to the next command
    private Command waitMs(long ms) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> timer.reset())
                .setExecute(() -> {})
                .setDone(() -> timer.milliseconds() >= ms)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // Moves both flower intake servos to the stowed (reset) position, then finishes right away
    private Command flowerStow() {
        return Command.build()
                .setStart(() -> intake.flowerStow())
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // Moves both flower intake servos to the active position, then finishes right away
    private Command flowerActive() {
        return Command.build()
                .setStart(() -> intake.flowerActive())
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }


    @Override
    public void init() {
        Scheduler.reset();

        intake = new Intake(hardwareMap);

        follower = Constants.create(hardwareMap);

        actions = new AutoActions(hardwareMap, follower, Vision.Alliance.BLUE);

        follower.setPose(start);   // added: tells the follower where the robot starts
    }

    @Override
    public void start() {
        schedule(
                sequential(
                        flowerStow(),                   // reset the flower intake at the start
                        actions.shootPollen(3500),

                        follow(follower, path1()),
                        flowerActive(),
                        actions.intakeOn(),
                        follow(follower, path2()),

                        waitMs(3000),

                        follow(follower, path3()),
                        waitMs(1000),
                        flowerStow(),
                        actions.intakeOff(),

                        follow(follower, path4()),
                        follow(follower, path5()),
                        actions.shootPollen(4000),
                        follow(follower, path6())


                )
        );
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        actions.update();
        actions.telemetry(telemetry);

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.update();
    }

    @Override
    public void stop() {
        actions.stop();
    }
}