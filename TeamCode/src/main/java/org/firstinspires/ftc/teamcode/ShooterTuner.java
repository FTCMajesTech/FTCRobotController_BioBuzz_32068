package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Tuning OpMode for the shooter's velocity control.
 *
 * CONTROLS (gamepad 1)
 *   A ............... flywheel on / off
 *   Dpad up/down .... target speed +/- 100 ticks/sec  (hold LEFT BUMPER for +/- 10)
 *   Dpad left/right . pick which setting to change (kS, kV, kP, ready tolerance)
 *   Y / X ........... raise / lower the picked setting (hold LEFT BUMPER for smaller steps)
 *   Hold B .......... kV test: runs the motor at a fixed power with no speed control
 *   Right bumper .... after a kV test, copy the measured kV into the live setting
 *   Right trigger ... run the transfer to feed balls through (test shots)
 *   Left trigger .... NEW 12/17: hold = ramp in POLLEN position. Let go = NECTAR position.
 *   Back ............ reset shot stats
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

    private Shooter shooter;
    private Intake intake;

    private boolean flywheelOn = false;
    private double target = Shooter.DEFAULT_VELOCITY;

    // kV test
    private static final double KV_TEST_POWER = 0.7;   // at 12 V
    private double measuredKv = 0;
    private double kvTestVelocity = 0;

    // Which setting the Y/X buttons change
    private enum Setting { KS, KV, KP, TOLERANCE }
    private Setting selected = Setting.KP;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        intake.flowerStow();
        telemetry.addLine("ShooterTuner ready. Controls are listed at the top of ShooterTuner.java.");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean fine = gamepad1.left_bumper;

        // ---- Flywheel on/off ----
        if (gamepad1.aWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        // ---- Target speed ----
        double targetStep = fine ? 10 : 100;
        if (gamepad1.dpadUpWasPressed()) target += targetStep;
        if (gamepad1.dpadDownWasPressed()) target -= targetStep;
        target = Math.max(0, Math.min(Shooter.FREE_SPEED, target));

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
            shooter.setTargetVelocity(flywheelOn ? target : 0);
            shooter.update();
        }

        if (gamepad1.rightBumperWasPressed() && measuredKv > 0) {
            Shooter.kV = measuredKv;
        }

        if (gamepad1.backWasPressed()) {
            shooter.resetShotStats();
        }

        // ---- NEW 12/17: ramp position ----
        if (gamepad1.left_trigger > 0.2) {
            shooter.rampForPollen();
        } else {
            shooter.rampForNectar();
        }

        // ---- Feed balls ----
        if (gamepad1.right_trigger > 0.2) {
            intake.transferOn();
        } else {
            intake.transferOff();
        }

        // ---- Telemetry ----
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "off");
        telemetry.addData("Target", "%.0f ticks/s  (%.0f RPM)", target, Shooter.ticksPerSecToRpm(target));
        telemetry.addData("Actual", "%.0f ticks/s  (%.0f RPM)", shooter.getVelocity(), shooter.getRpm());
        telemetry.addData("Error", "%.0f", shooter.getError());
        telemetry.addData("Power", "%.3f", shooter.getPower());
        telemetry.addData("Battery", "%.2f V", shooter.getVoltage());
        telemetry.addData("READY", shooter.isReady());
        telemetry.addData("Ramp (hold L trigger = Pollen)", "%s%s",   // NEW 12/17
                shooter.getRamp(), shooter.isRampReady() ? "" : "  (moving...)");
        telemetry.addLine();
        telemetry.addData("Editing (dpad L/R)", selected);
        telemetry.addData((selected == Setting.KS ? "> " : "  ") + "kS", "%.4f", Shooter.kS);
        telemetry.addData((selected == Setting.KV ? "> " : "  ") + "kV", "%.7f", Shooter.kV);
        telemetry.addData((selected == Setting.KP ? "> " : "  ") + "kP", "%.5f", Shooter.kP);
        telemetry.addData((selected == Setting.TOLERANCE ? "> " : "  ") + "Ready tolerance", "%.0f", Shooter.READY_TOLERANCE);
        telemetry.addLine();
        telemetry.addData("kV test speed (hold B)", "%.0f ticks/s", kvTestVelocity);
        telemetry.addData("Measured kV (R bumper to use)", "%.7f", measuredKv);
        telemetry.addLine();
        telemetry.addData("Shots counted", shooter.getShotCount());
        telemetry.addData("Last shot lowest speed", "%.0f", shooter.getLastShotMinVelocity());
        telemetry.addData("Last shot recovery", "%.0f ms", shooter.getLastRecoveryMs());
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        shooter.update();
        intake.transferOff();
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
        }
    }
}