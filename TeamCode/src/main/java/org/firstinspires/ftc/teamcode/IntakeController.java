package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/18: runs the intake and transfer AUTOMATICALLY using the ball count from
// the color sensor (BallSensor). The driver never turns the intake on by hand.
//
//   Fewer than 4 balls ... intake IN, transfer forward (normal)
//   4 balls (FULL) ....... intake REVERSES (pushes extra balls away),
//                          transfer keeps running forward SLOWER to hold the balls at the gate
//   Shooting ............. CHANGED 12/18: transfer feeds one ball at a time (stops between balls
//                          while the flywheel recovers), even when full
//   Manual OUTTAKE ....... intake + transfer reverse (override, highest priority)
//   Manual INTAKE ........ intake + transfer forward, ignores the count (override)
//
// The count only goes UP from the sensor. For now it goes back to 0 with the reset button.
// (Lowering it after each shot comes later with the shooting sequence.)
// Opponent-Nectar eject is NOT in here yet (on hold, as agreed).
// =====================================================================================

public class IntakeController {

    // ================= Settings =================
    public static int MAX_BALLS = 4;                   // G407: a robot may control at most 4
    public static double FULL_INTAKE_POWER = -0.5;     // intake when full (negative = reverse)
    public static double FULL_TRANSFER_POWER = 0.5;    // transfer when full (slower, just holds the balls)
    public static double OUT_TRANSFER_POWER = -1.0;    // transfer during manual outtake
    public static double IGNORE_AFTER_OUTTAKE_MS = 500;   // balls rolling back out pass the sensor:
    // don't count anything during outtake and this long after

    public enum Mode { NORMAL, FULL, SHOOTING, MANUAL_IN, MANUAL_OUT }

    private final Intake intake;
    private final BallSensor sensor;

    private int count = 0;
    private int lastEntered = 0;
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
     * @param shooting  shooter is on (Circle held)
     * @param feedNow   NEW 12/18: shooter says the next ball may go in (gate open, flywheel at speed)
     */
    public void update(boolean manualIn, boolean manualOut, boolean shooting, boolean feedNow) {
        sensor.update();

        // ---- Count new balls (but not ones rolling back out during an outtake) ----
        long now = System.currentTimeMillis();
        if (wasOuttaking && !manualOut) outtakeEndMs = now;
        wasOuttaking = manualOut;

        int entered = sensor.getBallsEntered();
        int newBalls = entered - lastEntered;
        lastEntered = entered;
        boolean ignoring = manualOut || (now - outtakeEndMs) < IGNORE_AFTER_OUTTAKE_MS;
        if (!ignoring && newBalls > 0) count += newBalls;

        boolean full = count >= MAX_BALLS;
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
        } else {
            if (full) intake.setPower(FULL_INTAKE_POWER);
            else intake.in();                               // Intake.IN_POWER (set in Intake.java)

            if (shooting) {
                mode = Mode.SHOOTING;
                // CHANGED 12/18: feed only when the shooter is ready for the next ball
                if (feedNow) intake.transferOn();
                else intake.transferOff();
            } else if (full) {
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
        count = 0;
        wasFull = false;
    }

    public int getCount() { return count; }
    public boolean isFull() { return count >= MAX_BALLS; }
    /** True for one loop when the count reaches 4 (use it to rumble the controller). */
    public boolean justBecameFull() { return justBecameFull; }
    public Mode getMode() { return mode; }
    public BallSensor getSensor() { return sensor; }
}