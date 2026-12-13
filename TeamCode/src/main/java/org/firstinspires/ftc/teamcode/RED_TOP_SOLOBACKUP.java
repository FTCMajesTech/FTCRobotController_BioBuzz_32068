package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name="RED_TOP_SOLOBACKUP", group="Robot")
public class RED_TOP_SOLOBACKUP extends OpMode {
    private Follower follower;
    private Intake intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    /* //---------------- POSES ----------------
    // Start
    private final Pose start = poseFactory.of(55.3, 6.75, 90);

    // ---- NEW PATHS ----
    private final Pose point1 = poseFactory.of(52.75, 13.75, 90);
    // private final Pose point2Start = poseFactory.of(53.5, 15, 180);
    private final Pose point2 = poseFactory.of(30, 10.75, 180);
    // private final Pose point3Start = poseFactory.of(30, 10.75, 180);   // where path2 ends
    private final Pose point3 = poseFactory.of(58.75, 31.75, 90);
    private final Pose point4 = poseFactory.of(64, 133.75, 270); */

    // ---- OLD POSES (commented out) ----

    // 1) start -> GARDEN (near corner)
    private final Pose start = poseFactory.of(55.3, 6.75, 90);
    private final Pose gardenControl = poseFactory.of(46.75, 34.75, 0);
    private final Pose garden = poseFactory.of(15, 10, 180);

    // 2) GARDEN -> LAUNCH spot
    private final Pose gardenStart = poseFactory.of(15, 10, 180);
    private final Pose launchControl = poseFactory.of(46.75, 34.75, 0);
    private final Pose launch = poseFactory.of(56.046, 17.9656, 90);

    // 3) LAUNCH spot -> far wall
    private final Pose launchStart = poseFactory.of(56.046, 17.9656, 270);
    private final Pose farWallControl = poseFactory.of(66, 43, 0);
    private final Pose farWall = poseFactory.of(58.75, 124.75, 270);

    // 4) far wall sweep (move along the wall)
    private final Pose farWallSweepStart = poseFactory.of(58.75, 124.75, 270);
    private final Pose farWallSweepEnd = poseFactory.of(46.7791, 124.75, 90);

    // 5) far wall return (sweep back)
    private final Pose farWallReturnStart = poseFactory.of(46.7791, 124.75, 90);
    private final Pose farWallReturnEnd = poseFactory.of(58.75, 124.75, 270);

    // 6) far wall -> far corner
    private final Pose farCornerStart = poseFactory.of(58.75, 124.75, 270);
    private final Pose farCorner = poseFactory.of(23, 125, 150);

    // 7) far corner -> back to LAUNCH/start spot
    private final Pose returnStart = poseFactory.of(23, 125, 150);
    private final Pose returnControl = poseFactory.of(14.8758, 48.727, 0);
    private final Pose returnEnd = poseFactory.of(53.5, 10, 90);

    // 8) start spot -> left wall
    private final Pose leftWallStart = poseFactory.of(53.5, 10, 90);
    private final Pose leftWallControl = poseFactory.of(18, 43, 0);
    private final Pose leftWall = poseFactory.of(18, 107, 90);



   /* // ---------------- PATHS ----------------

    // ---- NEW PATHS ----
    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }
    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }
    */


    // ---- OLD PATHS (commented out) ----

    public Path toGarden() {
        return Paths.curve(start, gardenControl, garden).linear(start, garden);
        //return Paths.line(start, garden).linear(start, garden);
    }

    public Path toLaunch() {
        return Paths.curve(gardenStart, launchControl, launch).linear(gardenStart, launch);
       // return Paths.line(gardenStart, launch).linear(gardenStart, launch);
    }

    public Path toFarWall() {
         return Paths.curve(launchStart, farWallControl, farWall).linear(launchStart, farWall);
      //  return Paths.line(launchStart, farWall).linear(launchStart, farWall);
    }

    public Path sweep() {
        return Paths.line(farWallSweepStart, farWallSweepEnd).linear(farWallSweepStart, farWallSweepEnd);
    }

    public Path sweepBack() {
        return Paths.line(farWallReturnStart, farWallReturnEnd).linear(farWallReturnStart, farWallReturnEnd);
    }

    public Path toCorner() {
        return Paths.line(farCornerStart, farCorner).linear(farCornerStart, farCorner);
    }

    public Path toHome() {
         return Paths.curve(returnStart, returnControl, returnEnd).linear(returnStart, returnEnd);
        //return Paths.line(returnStart, returnEnd).linear(returnStart, returnEnd);
    }

    public Path toLeftWall() {
        return Paths.curve(leftWallStart, leftWallControl, leftWall).linear(leftWallStart, leftWall);
        //return Paths.line(leftWallStart, leftWall).linear(leftWallStart, leftWall);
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


    @Override
    public void init() {
        Scheduler.reset();

        intake = new Intake(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
    }

    @Override
    public void start() {
        schedule(
                sequential(
                       /* transferOn(),       // transfer on at the very start
                        waitMs(2000),       // wait 2 seconds for shooting
                        transferOff(),      // then turn the transfer off

                        intakeOn(),         // main intake on before the paths
                        transferOn(),       // transfer on with the intake

                        // ---- NEW PATHS ----
                        follow(follower, path1()),
                        follow(follower, path2()),

                        waitMs(2000),         // wait for intake

                        intakeOff(),        // main intake off after path 2
                        transferOff(),      // transfer off after path 2

                        follow(follower, path3()),
                        follow(follower, path4()),
                        intakeOn(),
                        transferOn(),
                        waitMs(2000) */

                       // ---- OLD SEQUENCE ----
                         follow(follower, toGarden()),
                         follow(follower, toLaunch()),
                         waitMs(3000),       // wait for shooting
                         follow(follower, toFarWall()),
                         //follow(follower, sweep()),
                         follow(follower, sweepBack()),
                         waitMs(3000),       // wait for shooting
                         follow(follower, toCorner()),
                         follow(follower, toHome()),
                         waitMs(3000),       // wait for shooting
                        follow(follower, toLeftWall())
                )
        );
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.update();
    }
}