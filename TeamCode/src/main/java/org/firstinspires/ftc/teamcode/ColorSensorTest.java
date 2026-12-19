package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/17, SIMPLIFIED 12/18: test OpMode for the intake color sensor ("colorsensor").
// CHANGED 12/18: only 3 settings to adjust, plus buttons that set the color split for you.
// (Every other setting lives in BallSensor.java and normally doesn't need changing.)
// =====================================================================================

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * CONTROLS (gamepad 1)
 *   Hold RIGHT TRIGGER ... run the intake + transfer
 *   A .................... clear the ball list
 *
 *   COLOR SETUP (do this first, and again at a new venue):
 *   B .... hold a POLLEN under the sensor, press B (records its green/red)
 *   X .... hold a red NECTAR under the sensor (intake pivoted), press X
 *   Y .... apply: sets the color split halfway between the two
 *
 *   SETTINGS (only if something's wrong - see the "IF..." hints on screen):
 *   Dpad left/right ... pick a setting      Dpad up/down ... change it
 */
@TeleOp(name = "ColorSensorTest", group = "Tuning")
public class ColorSensorTest extends OpMode {

    private BallSensor sensor;
    private Intake intake;

    // Color samples (average green/red of the last readings)
    private final double[] recentGR = new double[10];
    private int recentCount = 0, recentIndex = 0;
    private double pollenSample = 0, nectarSample = 0;

    private static final String[] SETTING_NAMES = {
            "Ball detect distance", "Color split (green/red)", "Intake power"};
    private int selected = 0;

    @Override
    public void init() {
        sensor = new BallSensor(hardwareMap);
        intake = new Intake(hardwareMap);
        intake.flowerStow();
        telemetry.addLine("ColorSensorTest ready. Press START.");
        telemetry.update();
    }

    private final com.qualcomm.robotcore.util.ElapsedTime loopTimer = new com.qualcomm.robotcore.util.ElapsedTime();   // NEW 12/18

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();   // NEW 12/18
        loopTimer.reset();
        // ---- Intake ----
        if (gamepad1.right_trigger > 0.2) {
            intake.in();
            intake.transferOn();
        } else {
            intake.stop();
            intake.transferOff();
        }
        if (gamepad1.aWasPressed()) sensor.resetCount();

        sensor.update();

        // Keep a short average of green/red for the B / X samples
        recentGR[recentIndex] = sensor.getGreenOverRed();
        recentIndex = (recentIndex + 1) % recentGR.length;
        recentCount = Math.min(recentCount + 1, recentGR.length);
        double avgGR = 0;
        for (int i = 0; i < recentCount; i++) avgGR += recentGR[i];
        avgGR /= Math.max(1, recentCount);

        // ---- Color setup buttons ----
        if (gamepad1.bWasPressed()) pollenSample = avgGR;
        if (gamepad1.xWasPressed()) nectarSample = avgGR;
        if (gamepad1.yWasPressed() && pollenSample > 0 && nectarSample > 0) {
            BallSensor.COLOR_SPLIT_GR = (pollenSample + nectarSample) / 2.0;
            BallSensor.COLOR_DEAD_BAND = Math.abs(pollenSample - nectarSample) / 4.0;
        }

        // ---- Settings ----
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % SETTING_NAMES.length;
        if (gamepad1.dpadLeftWasPressed()) selected = (selected + SETTING_NAMES.length - 1) % SETTING_NAMES.length;
        if (gamepad1.dpadUpWasPressed()) changeSetting(+1);
        if (gamepad1.dpadDownWasPressed()) changeSetting(-1);

        // ================= SCREEN =================
        telemetry.addLine("====== RIGHT NOW ======");
        telemetry.addData("Ball under sensor", !sensor.isBallPresent() ? "-" :
                sensor.isCurrentConfirmed() ? name(sensor.getCurrentBallType()) + "  (confirmed)" : "checking...");
        telemetry.addData("Distance", "%.1f      (loop %.0f ms)", sensor.getDistanceCm(), loopMs);   // CHANGED 12/18
        telemetry.addData("green/red", "%.2f%s", sensor.getGreenOverRed(),
                sensor.isClipped() ? "   MAXED OUT" : "");

        telemetry.addLine();
        telemetry.addLine("====== COLOR SETUP (B = Pollen, X = Nectar, Y = apply) ======");
        telemetry.addData("Pollen sample", pollenSample > 0 ? String.format("%.2f", pollenSample) : "press B");
        telemetry.addData("Nectar sample", nectarSample > 0 ? String.format("%.2f", nectarSample) : "press X");
        telemetry.addData("Split in use", "%.2f   (red below %.2f, Pollen above %.2f)",
                BallSensor.COLOR_SPLIT_GR,
                BallSensor.COLOR_SPLIT_GR - BallSensor.COLOR_DEAD_BAND,
                BallSensor.COLOR_SPLIT_GR + BallSensor.COLOR_DEAD_BAND);

        telemetry.addLine();
        telemetry.addLine("====== COUNTED: " + sensor.getBallsEntered()
                + "   rejected: " + sensor.getRejectedCount() + "   (A = clear) ======");
        List<BallSensor.BallRecord> history = sensor.getHistory();
        if (history.isEmpty()) telemetry.addLine("  none yet");
        for (int i = history.size() - 1; i >= Math.max(0, history.size() - 5); i--) {
            BallSensor.BallRecord b = history.get(i);
            String what = b.counted ? name(b.type) : "REJECTED: " + b.reason;
            telemetry.addLine(String.format("  #%d  %s", b.number, what));
            telemetry.addLine(String.format("        closest %.1f   green/red %.2f   color reads %d   %s",
                    b.closestCm, b.greenOverRed, b.colorReadings,
                    b.secondsAfterPrevious < 0 ? "" : String.format("+%.2f s", b.secondsAfterPrevious)));   // NEW 12/18
        }

        // NEW 12/18: what the sensor saw for the last group of balls ("|" = it decided a new ball started)
        telemetry.addLine();
        telemetry.addLine("====== LAST GROUP: " + sensor.getLastTraceBalls() + " record(s) ======");
        telemetry.addLine(sensor.getLastTrace().isEmpty() ? "  none yet" : sensor.getLastTrace());

        telemetry.addLine();
        telemetry.addLine("====== SETTINGS (dpad L/R pick, U/D change) ======");
        double[] values = {BallSensor.BALL_PRESENT_CM, BallSensor.COLOR_SPLIT_GR, Intake.IN_POWER};
        for (int i = 0; i < SETTING_NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-24s %.2f", i == selected ? ">" : " ", SETTING_NAMES[i], values[i]));
        }
        telemetry.addLine("IF a ball isn't noticed at all ... raise Ball detect distance");
        telemetry.addLine("IF it counts with NO ball ........ lower Ball detect distance");
        telemetry.addLine("IF wrong color ................... redo B / X / Y");
        telemetry.addLine("IF two balls count as one ........ lower Intake power");
        telemetry.addLine("IF MAXED OUT shows a lot ......... lower BallSensor.GAIN in code");
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        intake.transferOff();
    }

    private void changeSetting(int direction) {
        switch (selected) {
            case 0:
                // Ball detect distance. "Gone" and "read color" follow it automatically.
                BallSensor.BALL_PRESENT_CM = Math.max(1.0, BallSensor.BALL_PRESENT_CM + 0.1 * direction);
                BallSensor.BALL_GONE_CM = BallSensor.BALL_PRESENT_CM + 0.25;
                BallSensor.CLASSIFY_CM = BallSensor.BALL_PRESENT_CM;
                break;
            case 1:
                BallSensor.COLOR_SPLIT_GR = Math.max(0.1, BallSensor.COLOR_SPLIT_GR + 0.05 * direction);
                break;
            case 2:
                Intake.IN_POWER = Math.max(0.1, Math.min(1.0, Intake.IN_POWER + 0.05 * direction));
                break;
        }
    }

    private static String name(BallSensor.BallType type) {
        switch (type) {
            case POLLEN: return "POLLEN";
            case RED_NECTAR: return "RED NECTAR";
            case BLUE_NECTAR: return "BLUE NECTAR";
            case NECTAR: return "NECTAR";
            case UNKNOWN: return "???";
            default: return "-";
        }
    }
}