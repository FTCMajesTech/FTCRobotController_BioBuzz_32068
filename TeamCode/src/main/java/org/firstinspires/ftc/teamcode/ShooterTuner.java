package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Tuning OpMode for the shooter's velocity control.
 *
 * CONTROLS (gamepad 1)
 *   A ............... flywheel on / off
 *   Dpad up/down .... CHANGED 12/18: speed for the CURRENT ball (Pollen if L trigger held,
 *                     otherwise Nectar) +/- 100 ticks/sec (hold LEFT BUMPER for +/- 10)
 *   Dpad left/right . pick which setting to change (kS, kV, kP, ready tolerance)
 *   Y / X ........... raise / lower the picked setting (hold LEFT BUMPER for smaller steps)
 *   Hold B .......... kV test: runs the motor at a fixed power with no speed control
 *   Right bumper .... after a kV test, copy the measured kV into the live setting
 *   Right trigger ... CHANGED 12/18: OPENS THE GATE and feeds ONE BALL AT A TIME:
 *                     the transfer pauses after each shot until the flywheel is back to speed.
 *                     NEW 12/18: the intake also runs (at Intake.IN_POWER) the whole time it's held,
 *                     the same as in FCD
 *   Left trigger .... CHANGED 12/18: hold = POLLEN mode (Pollen ramp + Pollen speed).
 *                     Let go = NECTAR mode. Switching shows how long the speed change takes.
 *
 * NEW 12/17: TUNING THE RAMP POSITIONS
 *   Pick "Ramp POLLEN pos" or "Ramp NECTAR pos" with dpad left/right, then Y / X to move it
 *   (hold LEFT BUMPER for tiny steps). The ramp moves live while you're in that position:
 *   hold the left trigger to see/tune the Pollen spot, let go to see/tune the Nectar spot.
 *   Write the final numbers into Shooter.RAMP_POLLEN and Shooter.RAMP_NECTAR.
 *   Back ............ reset shot stats
 *
 * NEW 12/18: TUNING THE GATE
 *   Pick "Gate CLOSED pos" and use Y / X until it blocks the balls.
 *   Pick "Gate OPEN pos": the gate moves to its open spot while that line is picked,
 *   so you can see it. Use Y / X until the balls get through freely.
 *   Write the final numbers into Shooter.GATE_CLOSED and Shooter.GATE_OPEN.
 *
 * Settings changed here only last until the OpMode stops.
 * Write the final numbers into Shooter.java.
 *
 * TUNING ORDER
 *   1. kV test: hold B for about 3 seconds until the speed stops climbing, release, press right bumper.
 *   2. kS: set kP to 0. Turn the flywheel on at a low target (about 500). Raise kS until the
 *      actual speed is close to the target. Usually small (0 to 0.05).
 *   3. kV check: with kP still 0, try a few targets (1000, 1500, 2000). Actual should land close.
 *      If it's always a bit low, raise kV slightly. Always high, lower it.
 *   4. kP: raise kP until speed recovers quickly after a shot without bouncing around the target.
 *   5. Feed balls with the right trigger and watch "Last shot" stats. Shorter recovery is better.
 */
@TeleOp(name = "ShooterTuner", group = "Tuning")
public class ShooterTuner extends OpMode {

    // NEW 12/19: ---- DISTANCE TUNING (Limelight) ----
    // Stand at a distance, aim at the Hive, adjust the speed (dpad up/down) until shots go in,
    // then press the RIGHT STICK (click it in) to RECORD "distance -> speed" for the current ball
    // mode. LEFT STICK click = undo the last point for the current mode.
    // In INIT: Circle = red alliance, Square = blue (the Limelight only uses your alliance's tags).
    private Vision vision;
    private final java.util.TreeMap<Integer, Integer> nectarPoints = new java.util.TreeMap<>();
    private final java.util.TreeMap<Integer, Integer> pollenPoints = new java.util.TreeMap<>();
    private final java.util.ArrayList<Integer> nectarOrder = new java.util.ArrayList<>();
    private final java.util.ArrayList<Integer> pollenOrder = new java.util.ArrayList<>();
    private boolean wasRightStick = false, wasLeftStick = false;
    private String recordMsg = "";

    private Shooter shooter;
    private Intake intake;

    private boolean flywheelOn = false;
    // NEW 12/18: ball mode and speed-change timing
    private Shooter.Ramp ballMode = Shooter.Ramp.NECTAR;
    private final com.qualcomm.robotcore.util.ElapsedTime switchTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private boolean switching = false;
    private double lastSwitchMs = 0;
    private String lastSwitchName = "none yet";

    // kV test
    private static final double KV_TEST_POWER = 0.7;   // at 12 V
    private double measuredKv = 0;
    private double kvTestVelocity = 0;

    // Which setting the Y/X buttons change
    private enum Setting { KS, KV, KP, TOLERANCE, RAMP_POLLEN, RAMP_NECTAR, BRAKE_POWER, GATE_CLOSED, GATE_OPEN, SHOT_DIP, RESUME_TOL, MAX_FEED, MIN_PAUSE, FEED_POWER }   // CHANGED 12/18: added brake power and gate
    private Setting selected = Setting.KP;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        intake.flowerStow();
        vision = new Vision(hardwareMap);   // NEW 12/19
        if (PoseStorage.hasPose()) vision.setAlliance(PoseStorage.getAlliance());
        telemetry.addLine("ShooterTuner ready. Controls are listed at the top of ShooterTuner.java.");
        telemetry.update();
    }

    /** NEW 12/19: pick the alliance in INIT so the Limelight uses the right tags. */
    @Override
    public void init_loop() {
        if (gamepad1.bWasPressed()) vision.setAlliance(Vision.Alliance.RED);
        if (gamepad1.xWasPressed()) vision.setAlliance(Vision.Alliance.BLUE);
        telemetry.addData("Alliance (Circle = red, Square = blue)", vision.getAlliance());
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean fine = gamepad1.left_bumper;

        // ---- Flywheel on/off ----
        if (gamepad1.aWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        // ---- NEW 12/18: ball mode (left trigger) ----
        Shooter.Ramp newMode = gamepad1.left_trigger > 0.2 ? Shooter.Ramp.POLLEN : Shooter.Ramp.NECTAR;
        if (newMode != ballMode) {
            lastSwitchName = ballMode + " -> " + newMode;
            ballMode = newMode;
            switching = flywheelOn;      // time how long until READY at the new speed
            switchTimer.reset();
        }

        // ---- Speed for the current ball (CHANGED 12/18) ----
        double targetStep = fine ? 10 : 100;
        double change = 0;
        if (gamepad1.dpadUpWasPressed()) change = targetStep;
        if (gamepad1.dpadDownWasPressed()) change = -targetStep;
        if (ballMode == Shooter.Ramp.POLLEN) {
            Shooter.POLLEN_VELOCITY = Math.max(0, Math.min(Shooter.FREE_SPEED, Shooter.POLLEN_VELOCITY + change));
        } else {
            Shooter.NECTAR_VELOCITY = Math.max(0, Math.min(Shooter.FREE_SPEED, Shooter.NECTAR_VELOCITY + change));
        }
        double target = Shooter.speedFor(ballMode);

        // ---- Pick and change a setting ----
        Setting[] settings = Setting.values();
        if (gamepad1.dpadRightWasPressed()) {
            selected = settings[(selected.ordinal() + 1) % settings.length];
        }
        if (gamepad1.dpadLeftWasPressed()) {
            selected = settings[(selected.ordinal() + settings.length - 1) % settings.length];
        }
        if (gamepad1.yWasPressed()) changeSetting(+1, fine);
        if (gamepad1.xWasPressed()) changeSetting(-1, fine);

        // ---- Run the flywheel ----
        if (gamepad1.b) {
            // kV test: fixed power (adjusted for battery voltage), no speed control
            double power = KV_TEST_POWER * (Shooter.NOMINAL_VOLTAGE / shooter.getVoltage());
            shooter.runOpenLoop(power);
            kvTestVelocity = shooter.getFilteredVelocity();
            if (kvTestVelocity > 100) {
                measuredKv = (KV_TEST_POWER - Shooter.kS) / kvTestVelocity;
            }
        } else {
            shooter.setRamp(ballMode);                                    // CHANGED 12/18
            shooter.setTargetVelocity(flywheelOn ? target : 0);
            shooter.update();
            if (switching && shooter.isReady()) {                          // NEW 12/18
                switching = false;
                lastSwitchMs = switchTimer.milliseconds();
            }
        }

        if (gamepad1.rightBumperWasPressed() && measuredKv > 0) {
            Shooter.kV = measuredKv;
        }

        if (gamepad1.backWasPressed()) {
            shooter.resetShotStats();
        }

        // ---- Feed balls ----
        // CHANGED 12/18: the right trigger also opens the gate. While "Gate OPEN pos" is picked,
        // the gate stays open so you can see the position you're tuning.
        boolean feeding = gamepad1.right_trigger > 0.2;
        shooter.setGate(feeding || selected == Setting.GATE_OPEN);
        boolean pushing = feeding && shooter.canFeed();   // CHANGED 12/18: one pulse per ball
        shooter.setFeeding(pushing);
        if (pushing) {
            intake.setTransferPower(IntakeController.SHOOT_TRANSFER_POWER);   // CHANGED 12/18: same slower feed as FCD
        } else {
            intake.transferOff();
        }
        // NEW 12/18: intake runs while feeding (doesn't pause, same as FCD)
        if (feeding) intake.in();
        else intake.stop();

        // ---- NEW 12/19: distance tuning ----
        vision.update();
        boolean rs = gamepad1.right_stick_button, ls = gamepad1.left_stick_button;
        java.util.TreeMap<Integer, Integer> points = ballMode == Shooter.Ramp.POLLEN ? pollenPoints : nectarPoints;
        java.util.ArrayList<Integer> order = ballMode == Shooter.Ramp.POLLEN ? pollenOrder : nectarOrder;
        if (rs && !wasRightStick) {
            if (vision.hasTarget()) {
                int d = (int) Math.round(vision.getTargetDistanceIn());
                int v = (int) Math.round(Shooter.speedFor(ballMode));
                points.put(d, v);
                order.remove(Integer.valueOf(d));
                order.add(d);
                recordMsg = "recorded " + ballMode + "  " + d + " in -> " + v;
            } else {
                recordMsg = "NOT recorded: no tags seen";
            }
        }
        if (ls && !wasLeftStick && !order.isEmpty()) {
            int d = order.remove(order.size() - 1);
            points.remove(d);
            recordMsg = "removed " + ballMode + "  " + d + " in";
        }
        wasRightStick = rs;
        wasLeftStick = ls;

        // ---- Telemetry ----
        telemetry.addData("DISTANCE", vision.hasTarget()
                ? String.format("%.1f in   (click R stick = record, L stick = undo)", vision.getTargetDistanceIn())
                : "NO TAGS - aim at the Hive");                                                  // NEW 12/19
        telemetry.addData("NECTAR table", tableText(nectarPoints));                               // NEW 12/19
        telemetry.addData("POLLEN table", tableText(pollenPoints));                               // NEW 12/19
        if (!recordMsg.isEmpty()) telemetry.addData("Last", recordMsg);
        telemetry.addLine();
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "off");
        // NEW 12/18
        telemetry.addData("BALL MODE (hold L trigger = Pollen)", ballMode);
        telemetry.addData("  Nectar speed", "%.0f%s", Shooter.NECTAR_VELOCITY, ballMode == Shooter.Ramp.NECTAR ? "   <- active" : "");
        telemetry.addData("  Pollen speed", "%.0f%s", Shooter.POLLEN_VELOCITY, ballMode == Shooter.Ramp.POLLEN ? "   <- active" : "");
        telemetry.addData("Last speed change", switching ? "changing..." :
                String.format("%s took %.0f ms", lastSwitchName, lastSwitchMs));
        if (shooter.getPower() < 0) telemetry.addLine("  BRAKING");
        telemetry.addData("Target", "%.0f ticks/s  (%.0f RPM)", target, Shooter.ticksPerSecToRpm(target));
        telemetry.addData("Actual", "%.0f ticks/s  (%.0f RPM)", shooter.getVelocity(), shooter.getRpm());
        telemetry.addData("Error", "%.0f", shooter.getError());
        telemetry.addData("Power", "%.3f", shooter.getPower());
        telemetry.addData("Battery", "%.2f V", shooter.getVoltage());
        telemetry.addData("READY", shooter.isReady());
        telemetry.addData("Ramp", "%s%s",   // NEW 12/17
                shooter.getRamp(), shooter.isRampReady() ? "" : "  (moving...)");
        telemetry.addLine();
        telemetry.addData("Editing (dpad L/R)", selected);
        telemetry.addData((selected == Setting.KS ? "> " : "  ") + "kS", "%.4f", Shooter.kS);
        telemetry.addData((selected == Setting.KV ? "> " : "  ") + "kV", "%.7f", Shooter.kV);
        telemetry.addData((selected == Setting.KP ? "> " : "  ") + "kP", "%.5f", Shooter.kP);
        telemetry.addData((selected == Setting.TOLERANCE ? "> " : "  ") + "Ready tolerance", "%.0f", Shooter.READY_TOLERANCE);
        // NEW 12/17: ramp servo positions
        telemetry.addData((selected == Setting.RAMP_POLLEN ? "> " : "  ") + "Ramp POLLEN pos (L trigger)", "%.3f", Shooter.RAMP_POLLEN);
        telemetry.addData((selected == Setting.RAMP_NECTAR ? "> " : "  ") + "Ramp NECTAR pos", "%.3f", Shooter.RAMP_NECTAR);
        telemetry.addData((selected == Setting.BRAKE_POWER ? "> " : "  ") + "Brake power", "%.2f", Shooter.BRAKE_POWER);   // NEW 12/18
        // NEW 12/18: gate positions
        telemetry.addData((selected == Setting.GATE_CLOSED ? "> " : "  ") + "Gate CLOSED pos", "%.3f", Shooter.GATE_CLOSED);
        telemetry.addData((selected == Setting.GATE_OPEN ? "> " : "  ") + "Gate OPEN pos (gate opens while picked)", "%.3f", Shooter.GATE_OPEN);
        telemetry.addData("Gate", shooter.isGateOpen() ? "OPEN" : "closed");
        telemetry.addData((selected == Setting.SHOT_DIP ? "> " : "  ") + "Shot dip (counts as a shot)", "%.0f", Shooter.SHOT_DIP);   // NEW 12/18
        telemetry.addData((selected == Setting.RESUME_TOL ? "> " : "  ") + "Resume within (feed next ball)", "%.0f", Shooter.RESUME_TOLERANCE);   // NEW 12/18
        // NEW 12/18: feed pulse settings
        telemetry.addData((selected == Setting.MAX_FEED ? "> " : "  ") + "Max feed pulse (ms)", "%.0f", Shooter.MAX_FEED_MS);
        telemetry.addData((selected == Setting.MIN_PAUSE ? "> " : "  ") + "Pause between balls (ms)", "%.0f", Shooter.MIN_PAUSE_MS);
        telemetry.addData((selected == Setting.FEED_POWER ? "> " : "  ") + "Transfer feed power", "%.2f", IntakeController.SHOOT_TRANSFER_POWER);
        telemetry.addLine();
        telemetry.addData("kV test speed (hold B)", "%.0f ticks/s", kvTestVelocity);
        telemetry.addData("Measured kV (R bumper to use)", "%.7f", measuredKv);
        telemetry.addLine();
        telemetry.addData("BIGGEST DIP (Back = reset)", "%.0f ticks/s", shooter.getBiggestDip());   // NEW 12/18
        telemetry.addData("Feed", shooter.isFeedPaused() ? "PAUSED (recovering)" : (shooter.canFeed() ? "ready to feed" : "waiting for speed"));   // NEW 12/18
        telemetry.addData("Shots fired", shooter.getShotsFired());   // NEW 12/18
        telemetry.addData("Last pause between balls", "%.0f ms", shooter.getLastPauseMs());   // NEW 12/18
        telemetry.addData("LAST BALL", "%s after %.0f ms", shooter.wasLastShotSeen() ? "shot seen" : "TIMER (no dip)",
                shooter.getLastFeedMs());   // NEW 12/18
        telemetry.addData("Shots counted", shooter.getShotCount());
        telemetry.addData("Last shot lowest speed", "%.0f", shooter.getLastShotMinVelocity());
        telemetry.addData("Last shot recovery", "%.0f ms", shooter.getLastRecoveryMs());
        telemetry.update();
    }

    /** NEW 12/19: "40in 1180 | 56in 1250 | ..." (nearest first) */
    private static String tableText(java.util.TreeMap<Integer, Integer> points) {
        if (points.isEmpty()) return "(none yet)";
        StringBuilder sb = new StringBuilder();
        for (java.util.Map.Entry<Integer, Integer> e : points.entrySet()) {
            if (sb.length() > 0) sb.append(" | ");
            sb.append(e.getKey()).append("in ").append(e.getValue());
        }
        return sb.toString();
    }

    @Override
    public void stop() {
        vision.stop();   // NEW 12/19
        shooter.stop();
        shooter.update();
        shooter.closeGate();   // NEW 12/18
        intake.transferOff();
        intake.stop();         // NEW 12/18
    }

    private void changeSetting(int direction, boolean fine) {
        double scale = fine ? 0.1 : 1.0;
        switch (selected) {
            case KS:
                Shooter.kS = Math.max(0, Shooter.kS + direction * 0.01 * scale);
                break;
            case KV:
                Shooter.kV = Math.max(0, Shooter.kV + direction * 0.00001 * scale);
                break;
            case KP:
                Shooter.kP = Math.max(0, Shooter.kP + direction * 0.0001 * scale);
                break;
            case TOLERANCE:
                Shooter.READY_TOLERANCE = Math.max(5, Shooter.READY_TOLERANCE + direction * 10 * scale);
                break;
            // NEW 12/17: 0.01 per press, 0.001 with LEFT BUMPER held
            case RAMP_POLLEN:
                Shooter.RAMP_POLLEN = Math.max(0, Math.min(1, Shooter.RAMP_POLLEN + direction * 0.01 * scale));
                shooter.refreshRamp();
                break;
            case RAMP_NECTAR:
                Shooter.RAMP_NECTAR = Math.max(0, Math.min(1, Shooter.RAMP_NECTAR + direction * 0.01 * scale));
                shooter.refreshRamp();
                break;
            case BRAKE_POWER:   // NEW 12/18
                Shooter.BRAKE_POWER = Math.max(0, Math.min(0.5, Shooter.BRAKE_POWER + direction * 0.05 * scale));
                break;
            // NEW 12/18: 0.01 per press, 0.001 with LEFT BUMPER held
            case GATE_CLOSED:
                Shooter.GATE_CLOSED = Math.max(0, Math.min(1, Shooter.GATE_CLOSED + direction * 0.01 * scale));
                shooter.refreshGate();
                break;
            case SHOT_DIP:   // NEW 12/18: 10 per press, 1 with LEFT BUMPER held
                Shooter.SHOT_DIP = Math.max(10, Shooter.SHOT_DIP + direction * 10 * scale);
                break;
            case RESUME_TOL:   // NEW 12/18: 5 per press, 1 with LEFT BUMPER held
                Shooter.RESUME_TOLERANCE = Math.max(5, Shooter.RESUME_TOLERANCE + direction * 5 * (fine ? 0.2 : 1.0));
                break;
            case MAX_FEED:     // NEW 12/18: 50 ms per press, 10 with LEFT BUMPER
                Shooter.MAX_FEED_MS = Math.max(50, Shooter.MAX_FEED_MS + direction * 50 * (fine ? 0.2 : 1.0));
                break;
            case MIN_PAUSE:    // NEW 12/18: 50 ms per press, 10 with LEFT BUMPER
                Shooter.MIN_PAUSE_MS = Math.max(50, Shooter.MIN_PAUSE_MS + direction * 50 * (fine ? 0.2 : 1.0));
                break;
            case FEED_POWER:   // NEW 12/18: 0.05 per press, 0.01 with LEFT BUMPER
                IntakeController.SHOOT_TRANSFER_POWER = Math.max(0.1, Math.min(1.0,
                        IntakeController.SHOOT_TRANSFER_POWER + direction * 0.05 * (fine ? 0.2 : 1.0)));
                break;
            case GATE_OPEN:
                Shooter.GATE_OPEN = Math.max(0, Math.min(1, Shooter.GATE_OPEN + direction * 0.01 * scale));
                shooter.refreshGate();
                break;
        }
    }
}