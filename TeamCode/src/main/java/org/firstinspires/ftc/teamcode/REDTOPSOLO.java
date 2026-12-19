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

@Autonomous(name="REDTOPSOLO", group="Robot")
public class REDTOPSOLO extends OpMode {
    private Follower follower;
    private Intake intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    //---------------- POSES ----------------
    private final Pose start = poseFactory.of(55.75, 7, 90);
    private final Pose path1 = poseFactory.of(22.75, 10.75, 180);
    private final Pose path1Control1 = poseFactory.of(49.75, 37.75, 0);
    private final Pose point2Start = poseFactory.of(22.75, 10.75, 180);
    private final Pose point2 = poseFactory.of(10.75, 7.75, 180);
    private final Pose point3Start = poseFactory.of(10.75, 7.75, 180);
    private final Pose point3 = poseFactory.of(55.75, 10.75, 90);
    private final Pose point3Control1 = poseFactory.of(55.75, 37.75, 0);
    private final Pose point4 = poseFactory.of(64.75, 130.75, 270);
    private final Pose point4Control1 = poseFactory.of(70.75, 67.75, 0);
    private final Pose point5 = poseFactory.of(46.75, 106.75, 90);
    private final Pose point6Start = poseFactory.of(46.75, 106.75, 90);
    private final Pose point6 = poseFactory.of(46.75, 130.75, 90);
    private final Pose point7 = poseFactory.of(46.75, 109.75, 90);
    private final Pose point8Start = poseFactory.of(46.75, 109.75, 90);
    private final Pose point8 = poseFactory.of(13.75, 94.75, 0);


    // ---------------- PATHS ----------------
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }
    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).constant(point4);
    }
    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }
    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }
    public Path path7() {
        return Paths.line(point6, point7).reverseTangent();
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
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

    // Turns the transfer motor on (100%), then finishes right away so the sequence continues
    private Command transferOn() {
        return Command.build()
                .setStart(() -> intake.transferOn())
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // Turns the transfer motor off, then finishes right away so the sequence continues
    private Command transferOff() {
        return Command.build()
                .setStart(() -> intake.transferOff())
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // Turns the main intake on (100%), then finishes right away so the sequence continues
    private Command intakeOn() {
        return Command.build()
                .setStart(() -> intake.in())
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // Turns the main intake off, then finishes right away so the sequence continues
    private Command intakeOff() {
        return Command.build()
                .setStart(() -> intake.stop())
                .setExecute(() -> {})
                .setDone(() -> true)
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

        actions = new AutoActions(hardwareMap, follower, Vision.Alliance.RED);

        follower.setPose(start);   // added: tells the follower where the robot starts
    }

    @Override
    public void start() {
        schedule(
                sequential(
                        flowerStow(),                   // reset the flower intake at the start
                        actions.shootPollen(2000),
                        follow(follower, path1()),

                        intakeOn(),                     // intake on for path 2
                        follow(follower, path2()),
                        intakeOff(),                    // intake off after path 2

                        follow(follower, path3()),
                        waitMs(2000),
                        follow(follower, path4()),
                        waitMs(2000),
                        follow(follower, path5()),
                        flowerActive(),                 // flower intake goes down as path 6 starts
                        follow(follower, path6()),
                        flowerStow(),
                        follow(follower, path7()),
                        follow(follower, path8())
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