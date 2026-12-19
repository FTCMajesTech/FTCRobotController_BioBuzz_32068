package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/18: the whole shooting process on ONE button (hold RIGHT TRIGGER in FCD).
//
//   1. SPINNING UP .. flywheel + ramp set for the NEXT ball (Pollen or Nectar, oldest ball first).
//                     The gate opens once the flywheel is at speed, the ramp has moved, AND the
//                     robot is aimed (or the no-aim override is held).
//   2. FIRING ....... CHANGED 12/18: ONE FEED PULSE PER BALL (see Shooter.MAX_FEED_MS). Each pulse
//                     removes one ball from the list, then the transfer pauses until the flywheel
//                     is back to speed, and the ramp/speed switch if the next ball is different.
//                     Feeding also pauses if aim is lost. The gate stays OPEN the whole time.
//   3. FLUSHING ..... NEW 12/18: after the last pulse, the transfer runs FLUSH_MS more to send out
//                     anything still sitting in the shooter (so nothing gets caught by the gate).
//   4. CLOSING ...... transfer stops, the gate closes after GATE_CLOSE_DELAY_MS, flywheel stops.
//   5. DONE ......... back to normal intake. Nothing else happens until the button is let go.
//
// If the count is 0 when the button is pressed, it still does one pulse (in case a ball wasn't counted).
// Letting go early: transfer stops, gate closes after the delay (no flush).
// =====================================================================================

public class ShootSequence {

    // ================= Settings =================
    // NEW 12/19: SIMPLE MODE (for competition). true = while the button is held the transfer feeds
    // CONTINUOUSLY (no pulses, no shot detection). The volley ends when the driver lets go.
    // One ball setting for the whole volley. false = the one-pulse-per-ball mode.
    public static boolean SIMPLE_FEED = false;   // CHANGED 12/19: automatic (one pulse per ball) is the default
    private Shooter.Ramp volleyType = Shooter.Ramp.NECTAR;

    public static double FLUSH_MS = 300;              // NEW 12/18: extra transfer time after the last ball
    public static double GATE_CLOSE_DELAY_MS = 300;   // transfer stops, wait this long, then close the gate

    public enum State { IDLE, SPINNING_UP, FIRING, FLUSHING, CLOSING, DONE }

    private final Shooter shooter;
    private final IntakeController intakeController;

    private State state = State.IDLE;
    private int lastShotsFired = 0;
    private long closingStartMs = 0;
    private long flushStartMs = 0;
    private int pulsesLeft = 0;            // NEW 12/18: feed pulses still to do this volley
    private Shooter.Ramp forced = null;
    private double lockedDistance = -1;    // NEW 12/19: distance used for the speed (-1 = unknown)    // NEW 12/18: manual Pollen/Nectar for the whole volley (null = per ball)
    private boolean feedNow = false;

    public ShootSequence(Shooter shooter, IntakeController intakeController) {
        this.shooter = shooter;
        this.intakeController = intakeController;
    }

    /**
     * Call once every loop, BEFORE intakeController.update() and shooter.update().
     * @param shootHeld  right trigger (or the no-aim override) is held
     * @param aimedOk    the robot is aimed at the target, OR the no-aim override is held
     */
    public void update(boolean shootHeld, boolean aimedOk) { update(shootHeld, aimedOk, null, -1); }

    /** CHANGED 12/19: old 3-argument form, distance unknown (fixed speeds). */
    public void update(boolean shootHeld, boolean aimedOk, Shooter.Ramp forcedType) { update(shootHeld, aimedOk, forcedType, -1); }

    /**
     * NEW 12/18: same, but forcedType = POLLEN or NECTAR shoots EVERY ball with that setting
     * (manual buttons). null = each ball uses its own setting from the color sensor.
     * The forced type is locked in when the volley starts.
     */
    public void update(boolean shootHeld, boolean aimedOk, Shooter.Ramp forcedType, double distanceIn) {
        long now = System.currentTimeMillis();
        // NEW 12/19: distance for the speed table. Follows the Limelight while spinning up; LOCKED once
        // the gate opens, so the speed doesn't wander mid-volley.
        if (state != State.FIRING && state != State.FLUSHING && state != State.CLOSING) {
            if (distanceIn >= 0) lockedDistance = distanceIn;
            else if (state == State.IDLE) lockedDistance = -1;
        }

        // ---- Each finished feed pulse = one ball gone (oldest first) ----
        int shots = shooter.getShotsFired();
        if (shots > lastShotsFired) {
            for (int i = lastShotsFired; i < shots; i++) {
                intakeController.onShot();
                pulsesLeft--;
            }
        }
        lastShotsFired = shots;

        // ---- Button let go: stop safely ----
        if (!shootHeld) {
            if (state == State.FIRING || state == State.FLUSHING) startClosing(now);
            else if (state == State.SPINNING_UP || state == State.DONE) finish();
        }

        switch (state) {
            case IDLE:
                feedNow = false;
                if (shootHeld) {
                    forced = forcedType;                       // NEW 12/18
                    volleyType = forced != null ? forced : intakeController.nextBall();   // NEW 12/19
                    state = State.SPINNING_UP;
                    pulsesLeft = Math.max(1, intakeController.getCount());   // at least one pulse
                }
                break;

            case SPINNING_UP:
                setForNextBall();
                feedNow = false;
                if (shooter.isReady() && shooter.isRampReady() && aimedOk) {
                    shooter.openGate();
                    state = State.FIRING;
                }
                break;

            case FIRING:
                if (SIMPLE_FEED) {                             // NEW 12/19: just keep feeding while held
                    shooter.setForBall(volleyType, lockedDistance);
                    feedNow = shooter.isGateOpen() && aimedOk;
                    break;
                }
                setForNextBall();
                feedNow = shooter.isGateOpen() && shooter.canFeed() && aimedOk;
                if (pulsesLeft <= 0) {                         // every ball has had its pulse
                    intakeController.resetCount();             // robot is empty
                    state = State.FLUSHING;
                    flushStartMs = now;
                    feedNow = true;
                }
                break;

            case FLUSHING:
                feedNow = true;                                // push out anything left in the shooter
                if (now - flushStartMs >= FLUSH_MS) startClosing(now);
                break;

            case CLOSING:
                feedNow = false;                               // transfer stopped, gate still open
                if (now - closingStartMs >= GATE_CLOSE_DELAY_MS) {
                    shooter.closeGate();
                    shooter.stop();
                    state = shootHeld ? State.DONE : State.IDLE;
                }
                break;

            case DONE:
                feedNow = false;                               // waits for the button to be let go
                break;
        }
        shooter.setFeeding(!SIMPLE_FEED && feedNow && state == State.FIRING);   // NEW 12/18: pulse timing only counts while firing
    }

    /** Ramp + flywheel speed for the next ball. Not changed during the pause right after a shot. */
    private void setForNextBall() {
        if (SIMPLE_FEED) { shooter.setForBall(volleyType, lockedDistance); return; }   // NEW 12/19
        if (!shooter.isFeedPaused()) shooter.setForBall(forced != null ? forced : intakeController.nextBall(), lockedDistance);
    }

    private void startClosing(long now) {
        if (SIMPLE_FEED) intakeController.resetCount();   // NEW 12/19: driver let go = assume empty
        state = State.CLOSING;
        closingStartMs = now;
        feedNow = false;
    }

    private void finish() {
        shooter.closeGate();
        shooter.stop();
        feedNow = false;
        state = State.IDLE;
    }

    /** True while the shooter is in use (the intake controller treats the transfer differently). */
    public boolean isActive() { return state == State.SPINNING_UP || state == State.FIRING
            || state == State.FLUSHING || state == State.CLOSING; }

    /** NEW 12/18: stop right away (unjam button). Gate is left to the caller. */
    public void cancel() {
        state = State.IDLE;
        feedNow = false;
        pulsesLeft = 0;
        lastShotsFired = shooter.getShotsFired();
        shooter.setFeeding(false);
    }

    public int getPulsesLeft() { return pulsesLeft; }
    /** NEW 12/19: the distance the speed is based on (-1 = unknown, fixed speed). */
    public double getDistanceUsed() { return lockedDistance; }
    /** NEW 12/18: the forced ball setting for this volley, or null if each ball uses its own. */
    public Shooter.Ramp getForced() { return isActive() ? forced : null; }
    /** True when the transfer may push the next ball into the shooter. */
    public boolean feedNow() { return feedNow; }
    public State getState() { return state; }
}