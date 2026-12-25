package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// =====================================================================================
// NEW FILE 12/19 (CHANGED 12/19: simple TIMER version, auto only).
// Ready-made commands for the autonomous. You write the paths; put these between them.
//
// SETUP in your auto:
//   field:   private AutoActions actions;
//   init():  actions = new AutoActions(hardwareMap, follower, Vision.Alliance.RED);   (after follower)
//   loop():  follower.update(); Scheduler.execute(); actions.update(); actions.telemetry(telemetry);
//   stop():  actions.stop();
//
// COMMANDS
//   actions.shootPollen(2000)   flywheel to the Pollen speed + ramp to Pollen. When the flywheel
//                               reaches speed: gate OPENS, transfer runs at SHOOT_TRANSFER_POWER (0.5)
//                               and intake at SHOOT_INTAKE_POWER (0.7) for the time you give (ms). Then the transfer stops, the gate closes,
//                               the flywheel stops. If the flywheel never reaches speed it shoots
//                               anyway after SPINUP_TIMEOUT_MS, so the auto can't get stuck.
//   actions.intakeOn()          intake at INTAKE_POWER (1.0), transfer at TRANSFER_POWER (0.7)
//   actions.intakeOff()         intake and transfer off
//   actions.waitMs(500)         wait
//
// NEW 12/24: HIVE TIP CHECK (only runs in autos that call actions.watchHive() in init())
//   actions.watchHive()         call once in init(): the camera remembers which of our CELLS is up
//   actions.checkHive()         command: right after a volley, WITHOUT moving, looks for that CELL again
//                               CHANGED 12/24: tags MOVED up/down (ty) or disappeared = tipped
//   actions.isHiveTipped()      the answer. Unknown (tags never seen) counts as tipped.
//
// The robot's pose and alliance are saved for TeleOp every loop (PoseStorage).
// =====================================================================================

public class AutoActions {

    // ================= Settings =================
    public static double SHOOT_TRANSFER_POWER = 0.65;  // CHANGED 12/19: transfer while shooting (was 0.7)
    public static double SHOOT_INTAKE_POWER = 0.7;    // intake while shooting
    public static double INTAKE_POWER = 1.0;          // intake during intakeOn()
    public static double TRANSFER_POWER = 0.7;        // transfer during intakeOn()
    public static double SPINUP_TIMEOUT_MS = 3000;    // shoot anyway if not at speed by then
    public static double GATE_CLOSE_DELAY_MS = 300;   // after feeding: transfer stops, then the gate closes

    // NEW 12/24: Hive tip check
    public static double HIVE_GONE_MS = 500;          // NEW 12/24: tags missing this long in a row = tipped (longer than any flicker)
    public static double HIVE_CHECK_MS = 2000;        // CHANGED 12/24: was 1000 (missed a slow tip). No movement for this long = not tipped
    public static double HIVE_MOVED_DEG = 0.5;        // NEW 12/24: ty this far from normal = moved (measured: normal 1.6, tipping 2.6)
    public static double HIVE_MOVED_MS = 100;         // NEW 12/24: must stay moved this long = tipped (so one bad reading doesn't count)
    public static double HIVE_MAX_AGE_MS = 200;       // NEW 12/24: ignore camera results older than this

    private final Shooter shooter;
    private final Intake intake;
    private final Vision vision;
    private final Follower follower;
    private final Vision.Alliance alliance;

    private boolean intakeRunning = false;
    private boolean shooting = false;
    private String status = "ready";

    // NEW 12/24: Hive tip check
    private enum Hive { WATCHING, CHECKING, TIPPED, NOT_TIPPED, UNKNOWN }   // NEW 12/24
    private Hive hive = Hive.WATCHING;                // NEW 12/24
    private boolean watchingHive = false;             // NEW 12/24: false = the camera isn't used (all other autos)
    private boolean startCellLocked = false;          // NEW 12/24: true once the first ball is fed
    private int startCell = -1;                       // NEW 12/24: first tag ID of the CELL that was up (30 or 34 red, 38 or 42 blue)
    private double normalTy = 0;                      // NEW 12/24: the tags' ty before shooting (smoothed)
    private double hiveMoved = 0;                     // NEW 12/24: how far ty is from normal right now, degrees
    private double biggestMove = 0;                   // NEW 12/24: biggest move during the check
    private double checkTookMs = 0;                   // NEW 12/24
    private boolean seesStartCell = false;            // NEW 12/24: seen in this loop
    private boolean moved = false;                    // NEW 12/24: the last reading was out of the normal spot
    private final ElapsedTime movedTimer = new ElapsedTime();   // NEW 12/24: how long it has been out of the normal spot
    private double longestGapMs = 0;                  // NEW 12/24: longest flicker seen before shooting
    private final ElapsedTime sinceSeen = new ElapsedTime();   // NEW 12/24: time since the start CELL was last seen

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
        shooter.update();
        lookAtHive();                                  // NEW 12/24: does nothing unless watchHive() was called
        if (!shooting) {
            if (intakeRunning) {
                intake.setPower(INTAKE_POWER);
                intake.setTransferPower(TRANSFER_POWER);
            } else {
                intake.stop();
                intake.transferOff();
            }
        }
        PoseStorage.save(follower.pose(), alliance);   // for TeleOp
    }

    /** Call every loop to show what the auto is doing. */
    public void telemetry(Telemetry t) {
        t.addData("AUTO", status);
        t.addData("SHOOTER", "%.0f / %.0f  gate %s", shooter.getVelocity(), shooter.getTargetVelocity(),
                shooter.isGateOpen() ? "OPEN" : "closed");
        if (watchingHive) hiveTelemetry(t);            // NEW 12/24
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

    // ================= Hive tip check (NEW 12/24, this whole section) =================

    /** Call once in init() to turn the tip check on. */
    public void watchHive() { watchingHive = true; }

    /** Reads the camera. Call every loop in init_loop(). update() already does it while the auto runs. */
    public void lookAtHive() {
        if (!watchingHive) return;
        vision.update();
        seesStartCell = false;                         // NEW 12/24
        boolean seen = vision.hasTarget() && vision.getStalenessMs() <= HIVE_MAX_AGE_MS;

        if (!startCellLocked) {
            // Before the first ball is fed: remember the CELL that is up, and measure the flicker
            if (startCell != -1) longestGapMs = Math.max(longestGapMs, sinceSeen.milliseconds());
            if (seen) {
                // CHANGED 12/24: also remember the normal ty (average, so one bad reading doesn't matter)
                boolean newCell = vision.getTargetCellBaseId() != startCell;
                double ty = vision.getTargetTyDeg();
                normalTy = newCell ? ty : 0.9 * normalTy + 0.1 * ty;
                startCell = vision.getTargetCellBaseId();
                sinceSeen.reset();
            }
        } else if (seen && vision.getTargetCellBaseId() == startCell) {
            sinceSeen.reset();                         // the same CELL is still in view
            seesStartCell = true;                      // NEW 12/24
            hiveMoved = Math.abs(vision.getTargetTyDeg() - normalTy);   // NEW 12/24
            boolean movedNow = hiveMoved >= HIVE_MOVED_DEG;             // NEW 12/24
            if (movedNow && !moved) movedTimer.reset();                 // NEW 12/24: just started moving
            moved = movedNow;                                           // NEW 12/24
            if (hive == Hive.CHECKING) biggestMove = Math.max(biggestMove, hiveMoved);   // NEW 12/24
        }
    }

    /** Run right after shootPollen(), before driving away. CHANGED 12/24: leaves as soon as the Hive moves, 2 s if it doesn't. */
    public Command checkHive() {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    hive = Hive.CHECKING;
                    timer.reset();
                    sinceSeen.reset();                 // the tags must be missing from NOW on
                    moved = false;                     // NEW 12/24
                    biggestMove = 0;                   // NEW 12/24
                })
                .setExecute(() -> {
                    if (hive != Hive.CHECKING) return;
                    if (startCell == -1) hive = Hive.UNKNOWN;                                  // never saw our tags
                    else if (sinceSeen.milliseconds() >= HIVE_GONE_MS) hive = Hive.TIPPED;
                        // CHANGED 12/24: the Hive moved = tipped, don't wait for it to finish
                    else if (seesStartCell && moved && movedTimer.milliseconds() >= HIVE_MOVED_MS) hive = Hive.TIPPED;
                        // CHANGED 12/24: only say "not tipped" while we can SEE the tags in their normal spot
                    else if (seesStartCell && !moved && timer.milliseconds() >= HIVE_CHECK_MS) hive = Hive.NOT_TIPPED;
                    checkTookMs = timer.milliseconds();   // NEW 12/24
                })
                .setDone(() -> hive != Hive.CHECKING)
                .setEnd(interrupted -> {})
                .requiring();
    }

    /** Only false when we are sure the Hive did NOT tip. */
    public boolean isHiveTipped() { return hive != Hive.NOT_TIPPED; }

    /** One line: what the camera knows about the Hive. */
    public void hiveTelemetry(Telemetry t) {
        if (hive == Hive.UNKNOWN) t.addData("HIVE", "UNKNOWN, never saw tags (using tipped)");
        else if (hive != Hive.WATCHING) t.addData("HIVE", "%s   %.1f s   moved %.1f deg", hive, checkTookMs / 1000, biggestMove);   // CHANGED 12/24
        else if (startCell == -1) t.addData("HIVE", "NO TAGS SEEN");
        else t.addData("HIVE", "up: %d-%d   ty %.1f   longest flicker %.0f ms (limit %.0f)",   // CHANGED 12/24: shows ty
                    startCell, startCell + 3, normalTy, longestGapMs, HIVE_GONE_MS);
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

    /** Shoot Pollen: wait for speed, then gate open + transfer 0.5 / intake 0.7 for feedMs. */
    public Command shootPollen(long feedMs) {
        final ElapsedTime timer = new ElapsedTime();
        final int[] phase = {0};          // 0 spin up, 1 feeding, 2 closing, 3 done
        return Command.build()
                .setStart(() -> {
                    shooting = true;
                    phase[0] = 0;
                    timer.reset();
                    shooter.setForBall(Shooter.Ramp.POLLEN);    // Pollen ramp + Pollen speed
                    status = "shoot: spinning up";
                })
                .setExecute(() -> {
                    switch (phase[0]) {
                        case 0:   // spin up, gate closed, transfer/intake off
                            intake.stop();
                            intake.transferOff();
                            boolean ready = shooter.isReady() && shooter.isRampReady();
                            if (ready || timer.milliseconds() >= SPINUP_TIMEOUT_MS) {
                                shooter.openGate();
                                startCellLocked = true;    // NEW 12/24: from here on the Hive could tip
                                phase[0] = 1;
                                timer.reset();
                                status = ready ? "shoot: feeding" : "shoot: feeding (NOT at speed, timed out)";
                            }
                            break;
                        case 1:   // feed for the set time
                            intake.setPower(SHOOT_INTAKE_POWER);
                            intake.setTransferPower(SHOOT_TRANSFER_POWER);
                            if (timer.milliseconds() >= feedMs) { phase[0] = 2; timer.reset(); }
                            break;
                        case 2:   // transfer stops, then the gate closes
                            intake.stop();
                            intake.transferOff();
                            if (timer.milliseconds() >= GATE_CLOSE_DELAY_MS) {
                                shooter.closeGate();
                                shooter.stop();
                                phase[0] = 3;
                            }
                            break;
                    }
                })
                .setDone(() -> phase[0] == 3)
                .setEnd(interrupted -> {
                    shooter.closeGate();
                    shooter.stop();
                    shooting = false;
                    status = "shot done";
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
}