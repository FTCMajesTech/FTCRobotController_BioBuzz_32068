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

// =====================================================================================
// CHANGED 12/24: HIVE TIP CHECK. Shoot 4 preloads, check the Hive, do the first intake, then:
//   TIPPED (or unknown) .. far end, second intake, shoot again, end spot (same as before)
//   NOT TIPPED ........... back to the start spot, shoot the same CELL again, end spot
// FIXED 12/24: poses and alliance are now RED (both were set up for blue).
// =====================================================================================
@Autonomous(name="REDTOPFULL", group="Robot")
public class REDTOPFULL extends OpMode {
    private Follower follower;
    private Intake intake;

    private AutoActions actions;

    private boolean readyToChoose = false;   // NEW 12/24: first intake done, time to pick the route
    private boolean routeChosen = false;     // NEW 12/24

    private final PoseFactory poseFactory = PoseFactory.degrees();   // FIXED 12/24: red side, no mirroring

    //---------------- POSES ----------------
    private final Pose start = poseFactory.of(57.75, 6.75, 90);
    private final Pose path1 = poseFactory.of(29.75, 46.75, 180);
    private final Pose path1Control1 = poseFactory.of(27.75, 20.75, 0);
    private final Pose point2Start = poseFactory.of(29.75, 46.75, 180);
    private final Pose point2 = poseFactory.of(13.75, 46.75, 180);
    private final Pose point3Start = poseFactory.of(13.75, 46.75, 180);
    private final Pose point3 = poseFactory.of(29.75, 46.75, 180);
    private final Pose point4Start = poseFactory.of(29.75, 46.75, 180);
    private final Pose point4 = poseFactory.of(39.75, 106.75, 270);
    private final Pose point4Control1 = poseFactory.of(14.75, 87.75, 0);
    private final Pose point5Start = poseFactory.of(39.75, 106.75, 270);
    private final Pose point5 = poseFactory.of(59.75, 133.75, 270);
    private final Pose point5Control1 = poseFactory.of(60.75, 105.75, 0);
    private final Pose point6Start = poseFactory.of(59.75, 133.75, 270);
    private final Pose point6 = poseFactory.of(46.75, 111.75, 90);
    private final Pose point7Start = poseFactory.of(46.75, 111.75, 90);
    private final Pose point7 = poseFactory.of(46.75, 127.75, 90);
    private final Pose point8Start = poseFactory.of(46.75, 127.75, 90);
    private final Pose point8 = poseFactory.of(46.75, 111.75, 90);
    private final Pose point9Start = poseFactory.of(46.75, 111.75, 90);
    private final Pose point9 = poseFactory.of(59.75, 133.75, 270);
    private final Pose point10Start = poseFactory.of(59.75, 133.75, 270);
    private final Pose point10 = poseFactory.of(9.75, 94.75, 0);
    private final Pose point10Control1 = poseFactory.of(33.75, 86.75, 0);
    private final Pose returnControl1 = poseFactory.of(27.75, 20.75, 0);   // NEW 12/24: same curve as path1, driven backwards
    private final Pose endControl1 = poseFactory.of(7.75, 55.75, 0);       // NEW 12/24: same control point as REDTOPPARK
    private final Pose flowerforNotTipped = poseFactory.of(46.75, 111.75, 90);
    private final Pose flowerforNotTippedControl = poseFactory.of(0, 80.75, 0);

    // ---------------- PATHS ----------------
    public Path path1() { //goes from starting to flower intake
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }


    public Path path2() { //goes in to the flower intake
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }


    public Path path3() { //goes out from the flower intake
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }


    public Path path4() { //goes to shooting position on other side
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }


    public Path path5() { //finalize in shooting position
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }


    public Path path6() { //goes to the flower intake
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }


    public Path path7() { //goes in the flower intake
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }


    public Path path8() { //goes out of the flower intake
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }


    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }


    public Path path10() {
        return Paths.curve(point10Start, point10Control1, point10).linear(point10Start, point10);
    }



    public Path pathReturn() { //if not tipped goes back to start
        return Paths.curve(point3, returnControl1, start).linear(point3, start);
    }


    public Path flowerforNotTipped() { // goes to flower on other side from start
        return Paths.curve(start,flowerforNotTippedControl, flowerforNotTipped).linear(start, flowerforNotTipped);
    }

    public Path parkforNotTipped() { // park after the getting the flower
        return Paths.curve(point8,point10Control1, point10).linear(point8, point10);
    }
    public Path parkforTipped() { // park after getting the flower
        return Paths.curve(point8,point10Control1, point10).linear(point8, point10);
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

        actions = new AutoActions(hardwareMap, follower, Vision.Alliance.RED);   // FIXED 12/24: was BLUE
        actions.watchHive();       // NEW 12/24: turn on the Hive tip check

        follower.setPose(start);   // added: tells the follower where the robot starts
    }

    // NEW 12/24: check this line before pressing Start
    @Override
    public void init_loop() {
        actions.lookAtHive();
        actions.hiveTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(
                sequential(
                        flowerStow(),                   // reset the flower intake at the start
                        actions.shootPollen(3000),
                        actions.checkHive(),            // NEW 12/24: did it tip? (robot stays still)

                        follow(follower, path1()),
                        flowerActive(),
                        actions.intakeOn(),
                        follow(follower, path2()),

                        waitMs(2000),

                        follow(follower, path3()),
                        waitMs(500),
                        flowerStow(),
                        actions.intakeOff(),
                        chooseRoute()                   // NEW 12/24: loop() starts the right route
                )
        );
    }

    // NEW 12/24: tells loop() that the first intake is done
    private Command chooseRoute() {
        return Command.build()
                .setStart(() -> readyToChoose = true)
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    // CHANGED 12/24: moved here from start(), the steps are the same as before
    private void startTippedRoute() {
        schedule(
                sequential(
                        follow(follower, path4()),
                        follow(follower, path5()),
                        actions.shootPollen(3000),

                        follow(follower, path6()),
                        flowerActive(),
                        actions.intakeOn(),
                        follow(follower,path7()),

                        waitMs(3000),

                        follow(follower,path8()),
                        waitMs(500),
                        flowerStow(),
                        actions.intakeOff(),

                        follow(follower,parkforTipped())
                )
        );
    }

    // NEW 12/24: the Hive did not tip, so shoot the same CELL again from the start spot
    private void startNotTippedRoute() {
        schedule(
                sequential(
                        follow(follower, pathReturn()),
                        actions.shootPollen(3000),
                        follow(follower, flowerforNotTipped()),

                        flowerActive(),
                        actions.intakeOn(),
                        follow(follower,path7()),

                        waitMs(3000),

                        follow(follower,path8()),
                        waitMs(500),
                        flowerStow(),
                        actions.intakeOff(),
                        follow(follower, parkforNotTipped())


                )
        );

    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        if (readyToChoose && !routeChosen) {            // NEW 12/24: runs once
            routeChosen = true;
            if (actions.isHiveTipped()) startTippedRoute();
            else startNotTippedRoute();
        }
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