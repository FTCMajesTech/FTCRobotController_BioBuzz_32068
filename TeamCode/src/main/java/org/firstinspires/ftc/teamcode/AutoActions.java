package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// =====================================================================================
// NEW FILE 12/19: ready-made commands for the autonomous (shooting, intake, Hive check).
// You write the paths; drop these commands between them in sequential(...).
//
// SETUP in your auto (see the example at the bottom of this file):
//   init():  actions = new AutoActions(hardwareMap, follower, Vision.Alliance.RED);
//   loop():  follower.update(); Scheduler.execute(); actions.update(); actions.telemetry(telemetry);
//
// COMMANDS
//   actions.shootPollen()        spin up, open the gate when ready, shoot BALLS_PER_VOLLEY Pollen one
//                                at a time, close the gate, stop the flywheel. Never longer than
//                                SHOOT_TIMEOUT_MS. Uses the fixed Pollen speed (Shooter.POLLEN_VELOCITY)
//                                unless you give a speed: shootPollen(1150)
//   actions.intakeOn() / intakeOff()   main intake on/off (the transfer holds balls by itself)
//   actions.waitMs(500)          wait
//   actions.rememberHive()       at the first shooting spot: remember which of our Hive cells is UP
//   actions.ifHiveTipped(a, b)   look at the Hive: if it TIPPED run command a, if not run command b.
//                                Put this LAST in your sequential(...): it starts the chosen branch.
//
// The robot's pose and alliance are saved for TeleOp every loop (PoseStorage), so FCD continues
// from where the auto ended.
// =====================================================================================

public class AutoActions {

    // ================= Settings =================
    public static int BALLS_PER_VOLLEY = 4;           // feed pulses per shootPollen()
    public static double SHOOT_TIMEOUT_MS = 5000;     // a volley never takes longer than this
    public static double FLUSH_MS = 300;              // extra transfer time after the last ball
    public static double GATE_CLOSE_DELAY_MS = 300;   // transfer stops, then the gate closes
    public static double HIVE_LOOK_MS = 500;          // how long ifHiveTipped() looks at the Hive
    public static boolean TIPPED_IF_UNSURE = false;   // can't see the Hive: assume tipped (true) or not (false)

    private final Shooter shooter;
    private final Intake intake;
    private final Vision vision;
    private final Follower follower;
    private final Vision.Alliance alliance;

    private boolean intakeRunning = false;
    private boolean shooting = false;
    private String status = "ready";
    private int upCellAtStart = -1;                   // which cell was UP when rememberHive() ran
    private String hiveResult = "-";
    private Command pendingBranch = null;             // scheduled by update(), outside the Scheduler

    public AutoActions(HardwareMap hardwareMap, Follower follower, Vision.Alliance alliance) {
        this.follower = follower;
        this.alliance = alliance;
        shooter = new Shooter(hardwareMap);
        shooter.setRamp(Shooter.Ramp.POLLEN);         // auto only shoots Pollen
        intake = new Intake(hardwareMap);
        vision = new Vision(hardwareMap);
        vision.setAlliance(alliance);
    }

    /** Call EVERY loop, after follower.update() and Scheduler.execute(). */
    public void update() {
        vision.update();
        shooter.update();
        if (!shooting) {
            // Not shooting: transfer HOLDS the balls against the closed gate; intake as set
            if (!shooter.isGateOpen()) intake.setTransferPower(IntakeController.FULL_TRANSFER_POWER);
            else intake.transferOff();
            if (intakeRunning) intake.in(); else intake.stop();
        }
        // Start a branch chosen by ifHiveTipped() (done here, not inside the Scheduler's own loop)
        if (pendingBranch != null) {
            Scheduler.schedule(pendingBranch);
            pendingBranch = null;
        }
        PoseStorage.save(follower.pose(), alliance);
    }

    /** Call every loop to show what the auto is doing. */
    public void telemetry(Telemetry t) {
        t.addData("AUTO", status);
        t.addData("HIVE", hiveResult);
        t.addData("SHOOTER", "%.0f / %.0f  gate %s", shooter.getVelocity(), shooter.getTargetVelocity(),
                shooter.isGateOpen() ? "OPEN" : "closed");
    }

    /** Call in the auto's stop(). */
    public void stop() {
        shooter.stop();
        shooter.update();
        shooter.closeGate();
        intake.stop();
        intake.transferOff();
        vision.stop();
    }

    // ================= Commands =================

    public Command waitMs(long ms) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> {})
                .setDone(() -> timer.milliseconds() >= ms)
                .setEnd(interrupted -> {})
                .requiring();
    }

    public Command intakeOn() {
        return instant(() -> { intakeRunning = true; status = "intake ON"; });
    }

    public Command intakeOff() {
        return instant(() -> { intakeRunning = false; status = "intake off"; });
    }

    /** Shoot a volley of Pollen at the fixed Pollen speed. */
    public Command shootPollen() { return shootPollen(-1); }

    /** Shoot a volley of Pollen at this flywheel speed (ticks/s). speed < 0 = Shooter.POLLEN_VELOCITY. */
    public Command shootPollen(double speed) {
        final ElapsedTime timer = new ElapsedTime();
        final ElapsedTime phaseTimer = new ElapsedTime();
        final int[] startShots = {0};
        final int[] phase = {0};          // 0 spin up, 1 firing, 2 flush, 3 closing, 4 done
        return Command.build()
                .setStart(() -> {
                    shooting = true;
                    timer.reset();
                    phase[0] = 0;
                    startShots[0] = shooter.getShotsFired();
                    shooter.setRamp(Shooter.Ramp.POLLEN);
                    shooter.setTargetVelocity(speed > 0 ? speed : Shooter.POLLEN_VELOCITY);
                    status = "shoot: spinning up";
                })
                .setExecute(() -> {
                    boolean timedOut = timer.milliseconds() >= SHOOT_TIMEOUT_MS;
                    switch (phase[0]) {
                        case 0:   // spin up (transfer holds balls against the closed gate)
                            intake.setTransferPower(IntakeController.FULL_TRANSFER_POWER);
                            if (shooter.isReady() && shooter.isRampReady()) {
                                shooter.openGate();
                                phase[0] = 1;
                                status = "shoot: firing";
                            } else if (timedOut) {
                                phase[0] = 3; phaseTimer.reset();
                                status = "shoot: TIMED OUT spinning up";
                            }
                            break;
                        case 1: { // one feed pulse per ball (same as TeleOp)
                            boolean feed = shooter.canFeed();
                            shooter.setFeeding(feed);
                            if (feed) intake.setTransferPower(IntakeController.SHOOT_TRANSFER_POWER);
                            else intake.transferOff();
                            int shots = shooter.getShotsFired() - startShots[0];
                            status = "shoot: firing " + shots + "/" + BALLS_PER_VOLLEY;
                            if (shots >= BALLS_PER_VOLLEY || timedOut) {
                                shooter.setFeeding(false);
                                phase[0] = 2; phaseTimer.reset();
                            }
                            break;
                        }
                        case 2:   // flush anything left in the shooter
                            intake.setTransferPower(IntakeController.SHOOT_TRANSFER_POWER);
                            if (phaseTimer.milliseconds() >= FLUSH_MS) { phase[0] = 3; phaseTimer.reset(); }
                            break;
                        case 3:   // transfer stops, then the gate closes
                            intake.transferOff();
                            if (phaseTimer.milliseconds() >= GATE_CLOSE_DELAY_MS) {
                                shooter.closeGate();
                                shooter.stop();
                                phase[0] = 4;
                            }
                            break;
                    }
                    if (intakeRunning) intake.in(); else intake.stop();
                })
                .setDone(() -> phase[0] == 4)
                .setEnd(interrupted -> {
                    shooter.setFeeding(false);
                    shooter.closeGate();
                    shooter.stop();
                    shooting = false;
                    status = "shot done";
                })
                .requiring();
    }

    /** At the first shooting spot: remember which of our Hive cells is UP (looks for up to HIVE_LOOK_MS). */
    public Command rememberHive() {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> { timer.reset(); upCellAtStart = -1; status = "looking at Hive"; })
                .setExecute(() -> { if (vision.hasTarget()) upCellAtStart = vision.getTargetCellBaseId(); })
                .setDone(() -> upCellAtStart >= 0 || timer.milliseconds() >= HIVE_LOOK_MS)
                .setEnd(interrupted -> hiveResult = upCellAtStart >= 0
                        ? "remembered UP cell " + upCellAtStart : "remember: NO TAGS SEEN")
                .requiring();
    }

    /**
     * Look at the Hive. TIPPED = a different cell of ours is now UP than when rememberHive() ran.
     * Then starts ifTipped or ifNotTipped. Put this LAST in your sequential(...).
     */
    public Command ifHiveTipped(Command ifTipped, Command ifNotTipped) {
        final ElapsedTime timer = new ElapsedTime();
        final int[] upNow = {-1};
        return Command.build()
                .setStart(() -> { timer.reset(); upNow[0] = -1; status = "checking Hive"; })
                .setExecute(() -> { if (vision.hasTarget()) upNow[0] = vision.getTargetCellBaseId(); })
                .setDone(() -> timer.milliseconds() >= HIVE_LOOK_MS)
                .setEnd(interrupted -> {
                    boolean tipped;
                    if (upNow[0] < 0 || upCellAtStart < 0) {
                        tipped = TIPPED_IF_UNSURE;
                        hiveResult = "UNSURE (no tags) -> " + (tipped ? "TIPPED" : "not tipped");
                    } else {
                        tipped = upNow[0] != upCellAtStart;
                        hiveResult = (tipped ? "TIPPED" : "not tipped") + "  (was " + upCellAtStart + ", now " + upNow[0] + ")";
                    }
                    pendingBranch = tipped ? ifTipped : ifNotTipped;
                })
                .requiring();
    }

    private Command instant(Runnable r) {
        return Command.build()
                .setStart(r)
                .setExecute(() -> {})
                .setDone(() -> true)
                .setEnd(interrupted -> {})
                .requiring();
    }

    /*
     ===================================== EXAMPLE =====================================
     (your paths + these commands, for the solo auto)

     private AutoActions actions;

     init():
         Scheduler.reset();
         follower = Constants.create(hardwareMap);
         follower.setPose(start);
         actions = new AutoActions(hardwareMap, follower, Vision.Alliance.RED);

     start():
         schedule(sequential(
             actions.rememberHive(),             // at the start, facing the Hive
             actions.shootPollen(),              // 4 preloads
             actions.intakeOn(),
             follow(follower, toGarden()),
             follow(follower, throughGarden()),  // make this one SLOW (see below)
             follow(follower, backToShootSpot1()),
             actions.ifHiveTipped(
                 sequential(                     // TIPPED: shoot from the other side
                     follow(follower, toShootSpot2()),
                     actions.shootPollen(),
                     follow(follower, toFlowerFromSpot2()),
                     actions.waitMs(1500),
                     follow(follower, backToShootSpot2()),
                     actions.shootPollen(),
                     actions.intakeOff(),
                     follow(follower, parkFromSpot2())),
                 sequential(                     // NOT tipped: shoot from here
                     actions.shootPollen(),
                     follow(follower, toFlowerFromSpot1()),
                     actions.waitMs(1500),
                     follow(follower, backToShootSpot1b()),
                     actions.shootPollen(),
                     actions.intakeOff(),
                     follow(follower, parkFromSpot1())))
         ));

     loop():
         follower.update();
         Scheduler.execute();
         actions.update();
         actions.telemetry(telemetry);
         telemetry.update();

     stop():
         actions.stop();

     SLOW PATH (driving slowly while intaking): add .with(...) to that path, e.g.
         Paths.line(a, b).linear(a, b).with(Constants.foresightConfig.maxPathSpeed.at(0.4))
     ====================================================================================
    */
}