package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/18: runs the intake and transfer AUTOMATICALLY using the ball count from
// the color sensor (BallSensor). The driver never turns the intake on by hand.
//
//   Fewer than 4 balls ... intake IN, transfer forward (normal)
//   4 balls (FULL) ....... CHANGED 12/18: intake STOPS (was: reverse),
//                          transfer keeps running forward to hold the balls at the gate
//   Shooting ............. CHANGED 12/18: INTAKE STOPS and the sensor doesn't count (a ball rolling
//                          back must not be counted again). Transfer: holds the balls against the
//                          closed gate while spinning up, then feeds one ball at a time.
//   Manual OUTTAKE ....... intake + transfer reverse (override, highest priority)
//   Manual INTAKE ........ intake + transfer forward, ignores the count (override)
//
// CHANGED 12/18: the robot remembers the TYPE of each ball in the order it came in
// (first in = first out). The count is how many are in that list. Each shot removes the
// first one (onShot()), and the reset button empties it.
// Opponent-Nectar eject is NOT in here yet (on hold, as agreed).
// =====================================================================================

import java.util.ArrayDeque;

public class IntakeController {

    // ================= Settings =================
    public static int MAX_BALLS = 4;                   // G407: a robot may control at most 4
    public static double FULL_INTAKE_POWER = 0.0;      // CHANGED 12/18: was -0.5 (reverse). Stopping is enough
    public static double FULL_TRANSFER_POWER = 1.0;    // CHANGED 12/18: was 0.5 (Pollen slipped out). Transfer when full
    public static double OUT_TRANSFER_POWER = -1.0;    // transfer during manual outtake
    public static double SHOOT_TRANSFER_POWER = 0.6;   // NEW 12/18: TUNE. Transfer while feeding the shooter.
    // Slower so two balls don't go in together and jam.
    public static double IGNORE_AFTER_OUTTAKE_MS = 500;   // balls rolling back out pass the sensor:
    // don't count anything during outtake and this long after

    public enum Mode { NORMAL, FULL, SHOOTING, MANUAL_IN, MANUAL_OUT }

    private final Intake intake;
    private final BallSensor sensor;

    // CHANGED 12/18: the balls inside, oldest first (replaces the plain count)
    private final ArrayDeque<Shooter.Ramp> balls = new ArrayDeque<>();
    private int lastEntered = 0;
    private int enteredAtLastAdd = -1;      // which sensor ball the newest entry came from
    private long outtakeEndMs = 0;
    private boolean wasOuttaking = false;
    private boolean wasFull = false;
    private boolean justBecameFull = false;
    private Mode mode = Mode.NORMAL;

    public IntakeController(Intake intake, BallSensor sensor) {
        this.intake = intake;
        this.sensor = sensor;
    }

    /**
     * Call once every loop.
     * @param manualIn  override button held: intake + transfer forward no matter the count
     * @param manualOut override button held: intake + transfer reverse
     * @param shooting   the shooting sequence is running
     * @param feedNow    NEW 12/18: shooter says the next ball may go in (gate open, flywheel at speed)
     * @param gateClosed NEW 12/18: gate is closed, so the transfer can safely hold the balls up
     */
    public void update(boolean manualIn, boolean manualOut, boolean shooting, boolean feedNow, boolean gateClosed) {
        sensor.update();

        // ---- Count new balls (but not ones rolling back out during an outtake) ----
        long now = System.currentTimeMillis();
        // CHANGED 12/18: also no counting while shooting (and IGNORE_AFTER_OUTTAKE_MS after)
        boolean quiet = manualOut || shooting;
        if (wasOuttaking && !quiet) outtakeEndMs = now;
        wasOuttaking = quiet;

        int entered = sensor.getBallsEntered();
        int newBalls = entered - lastEntered;
        lastEntered = entered;
        boolean ignoring = quiet || (now - outtakeEndMs) < IGNORE_AFTER_OUTTAKE_MS;
        if (!ignoring && newBalls > 0) {
            for (int i = 0; i < newBalls; i++) balls.addLast(rampFor(sensor.getCurrentBallType()));
            enteredAtLastAdd = entered;
        }
        // NEW 12/18: while the newest ball is still under the sensor, keep updating its type
        // (the color gets more certain the longer it's seen)
        if (!balls.isEmpty() && entered == enteredAtLastAdd && sensor.isCurrentConfirmed()) {
            balls.pollLast();
            balls.addLast(rampFor(sensor.getCurrentBallType()));
        }

        boolean full = balls.size() >= MAX_BALLS;
        justBecameFull = full && !wasFull;
        wasFull = full;

        // ---- Pick what the motors do (first match wins) ----
        if (manualOut) {
            mode = Mode.MANUAL_OUT;
            intake.out();                                   // Intake.OUT_POWER (-1.0)
            intake.setTransferPower(OUT_TRANSFER_POWER);
        } else if (manualIn) {
            mode = Mode.MANUAL_IN;
            intake.setPower(1.0);
            intake.transferOn();
        } else if (shooting) {
            // CHANGED 12/18: intake OFF while shooting
            mode = Mode.SHOOTING;
            intake.stop();
            if (feedNow) intake.setTransferPower(SHOOT_TRANSFER_POWER);     // CHANGED 12/18: slower feed
            else if (gateClosed) intake.setTransferPower(FULL_TRANSFER_POWER);   // hold balls up against the gate
            else intake.transferOff();                                       // pause between shots
        } else {
            if (full) intake.setPower(FULL_INTAKE_POWER);
            else intake.in();                               // Intake.IN_POWER (set in Intake.java)

            if (full) {
                mode = Mode.FULL;
                intake.setTransferPower(FULL_TRANSFER_POWER);
            } else {
                mode = Mode.NORMAL;
                intake.transferOn();
            }
        }
    }

    /** Stop both motors (end of OpMode). */
    public void stop() {
        intake.stop();
        intake.transferOff();
    }

    /** Driver's reset button: the robot is empty now. */
    public void resetCount() {
        balls.clear();
        enteredAtLastAdd = -1;
        wasFull = false;
    }

    /** NEW 12/18: a ball was shot. Removes the oldest ball from the list. */
    public void onShot() {
        balls.pollFirst();
    }

    /** NEW 12/18: ramp setting for the next ball to be shot (Nectar if unknown or empty: bigger gap is safer). */
    public Shooter.Ramp nextBall() {
        Shooter.Ramp next = balls.peekFirst();
        return next == null ? Shooter.Ramp.NECTAR : next;
    }

    /** NEW 12/18: the balls inside, oldest first, e.g. "P N P". */
    public String getBallList() {
        StringBuilder sb = new StringBuilder();
        for (Shooter.Ramp r : balls) sb.append(r == Shooter.Ramp.POLLEN ? "P " : "N ");
        return sb.length() == 0 ? "(empty)" : sb.toString().trim();
    }

    /** Pollen is the only yellow ball; everything else (red, blue, unsure) uses the Nectar setting. */
    private static Shooter.Ramp rampFor(BallSensor.BallType type) {
        return type == BallSensor.BallType.POLLEN ? Shooter.Ramp.POLLEN : Shooter.Ramp.NECTAR;
    }

    public int getCount() { return balls.size(); }
    public boolean isFull() { return balls.size() >= MAX_BALLS; }
    /** True for one loop when the count reaches 4 (use it to rumble the controller). */
    public boolean justBecameFull() { return justBecameFull; }
    public Mode getMode() { return mode; }
    public BallSensor getSensor() { return sensor; }
}