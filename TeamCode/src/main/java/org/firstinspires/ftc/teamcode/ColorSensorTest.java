package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/17: test OpMode for the shooter color sensor ("colorsensor").
// =====================================================================================

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

/**
 * CONTROLS (gamepad 1)
 *   Hold RIGHT TRIGGER ... run the intake + transfer to push balls past the sensor
 *   A .................... clear the ball list
 *   Dpad left / right .... CHANGED 12/17: pick a setting (shown with ">")
 *   Dpad up / down ....... change the picked setting
 *   Settings changed here reset when the OpMode stops. Write the good ones into BallSensor.java.
 *
 * TESTS
 *   1. Hold one ball still in front of the sensor (or let it rest on the closed gate).
 *      "Right now" should say YES and the right ball type.
 *   2. Feed balls through one at a time. Each one should add ONE line to the list.
 *   3. Feed a fast volley of touching balls. Still one line per ball?
 *      The "s after previous" number is the gap between balls (the ramp servo needs about 0.1 s).
 */
@TeleOp(name = "ColorSensorTest", group = "Tuning")
public class ColorSensorTest extends OpMode {

    private BallSensor sensor;
    private Intake intake;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        sensor = new BallSensor(hardwareMap);
        intake = new Intake(hardwareMap);
        intake.flowerStow();
        telemetry.addLine("ColorSensorTest ready. Press START.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // ---- Controls ----
        if (gamepad1.right_trigger > 0.2) {
            intake.in();
            intake.transferOn();
        } else {
            intake.stop();
            intake.transferOff();
        }
        if (gamepad1.aWasPressed()) sensor.resetCount();
        // CHANGED 12/17: dpad left/right picks a setting, up/down changes it
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % SETTING_NAMES.length;
        if (gamepad1.dpadLeftWasPressed()) selected = (selected + SETTING_NAMES.length - 1) % SETTING_NAMES.length;
        if (gamepad1.dpadUpWasPressed()) changeSetting(+1);
        if (gamepad1.dpadDownWasPressed()) changeSetting(-1);

        sensor.update();

        // ---- RIGHT NOW ----
        telemetry.addLine("====== RIGHT NOW ======");
        telemetry.addData("Ball in front", sensor.isBallPresent() ? "YES" : "no");
        telemetry.addData("Ball under sensor (so far)", name(sensor.getCurrentBallType()));   // NEW 12/17
        telemetry.addData("BALL TYPE (steady)", name(sensor.getSteadyType()));    // CHANGED 12/17: the one to trust
        telemetry.addData("This reading", name(sensor.getLiveType()));           // NEW 12/17: can flicker
        telemetry.addData("Distance", "%.1f cm smoothed  (%.1f raw)   ball < %.1f",   // CHANGED 12/17
                sensor.getDistanceCm(), sensor.getRawDistanceCm(), BallSensor.BALL_PRESENT_CM);
        telemetry.addData("Color", "hue %.0f   sat %.2f   bright %.2f",
                sensor.getHue(), sensor.getSaturation(), sensor.getBrightness());

        // ---- BALL LIST ----
        List<BallSensor.BallRecord> history = sensor.getHistory();
        telemetry.addLine();
        // CHANGED 12/17: "entered" counts a ball as soon as it arrives (a ball can sit under the sensor)
        telemetry.addLine("====== BALLS ENTERED: " + sensor.getBallsEntered()
                + "   passed: " + sensor.getBallCount() + "   (A = clear) ======");
        if (history.isEmpty()) {
            telemetry.addLine("  none yet - feed some balls past the sensor");
        }
        // newest first, last 6
        for (int i = history.size() - 1; i >= Math.max(0, history.size() - 6); i--) {
            BallSensor.BallRecord b = history.get(i);
            String gap = b.secondsAfterPrevious < 0 ? "first ball" :
                    String.format("%.2f s after previous", b.secondsAfterPrevious);
            telemetry.addLine(String.format("  #%d  %-12s  %s", b.number, name(b.type), gap));
            // CHANGED 12/17: what the SIZE said and what the COLOR said, so you can see if they agree
            telemetry.addLine(String.format("        size: %s (closest %.1f cm)   color: %s (%d readings, sat %.2f, hue %.0f)",
                    b.nectarSize ? "NECTAR" : "POLLEN", b.closestCm,
                    name(b.colorType), b.colorReadings, b.bestSat, b.hue));
        }

        // ---- SETTINGS ----
        telemetry.addLine();
        // CHANGED 12/17: all settings, ">" = the one dpad up/down changes
        telemetry.addLine("====== SETTINGS (dpad L/R pick, U/D change) ======");
        double[] values = {BallSensor.BALL_PRESENT_CM, BallSensor.BALL_GONE_CM,
                BallSensor.CLASSIFY_CM, BallSensor.SPLIT_CM, BallSensor.GAIN, BallSensor.MIN_SATURATION,
                BallSensor.NECTAR_CLOSER_THAN_CM, BallSensor.FILTER_SIZE, BallSensor.GONE_READINGS};
        for (int i = 0; i < SETTING_NAMES.length; i++) {
            telemetry.addLine(String.format("%s %-28s %.2f", i == selected ? ">" : " ", SETTING_NAMES[i], values[i]));
        }
        telemetry.addData("Loop time", "%.0f ms", loopMs);
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        intake.transferOff();
    }

    // NEW 12/17: settings that can be changed live
    private static final String[] SETTING_NAMES = {
            "Ball present if closer (cm)", "Ball gone if farther (cm)",
            "Read color if closer (cm)", "Dip between balls (cm)", "Gain (brightness)",
            "Min color strength (sat)",   // NEW 12/17
            "Nectar if closer than (cm)",   // NEW 12/17
            "Hole filter (readings)",       // NEW 12/17: 1 = off, 3 = normal, 5 = strong
            "Gone after (readings)"};       // NEW 12/17
    private int selected = 0;

    private void changeSetting(int direction) {
        switch (selected) {
            case 0: BallSensor.BALL_PRESENT_CM = Math.max(0.5, BallSensor.BALL_PRESENT_CM + 0.5 * direction); break;
            case 1: BallSensor.BALL_GONE_CM = Math.max(0.5, BallSensor.BALL_GONE_CM + 0.5 * direction); break;
            case 2: BallSensor.CLASSIFY_CM = Math.max(0.5, BallSensor.CLASSIFY_CM + 0.5 * direction); break;
            case 3: BallSensor.SPLIT_CM = Math.max(0.1, BallSensor.SPLIT_CM + 0.1 * direction); break;
            case 4: BallSensor.GAIN = (float) Math.max(0.5, BallSensor.GAIN + 0.5 * direction); break;
            case 5: BallSensor.MIN_SATURATION = Math.max(0.0, BallSensor.MIN_SATURATION + 0.05 * direction); break;   // NEW 12/17
            case 6: BallSensor.NECTAR_CLOSER_THAN_CM = Math.max(0.5, BallSensor.NECTAR_CLOSER_THAN_CM + 0.1 * direction); break;   // NEW 12/17
            case 7: BallSensor.FILTER_SIZE = Math.max(1, Math.min(7, BallSensor.FILTER_SIZE + 2 * direction)); break;   // NEW 12/17: 1, 3, 5, 7
            case 8: BallSensor.GONE_READINGS = Math.max(1, Math.min(10, BallSensor.GONE_READINGS + direction)); break;  // NEW 12/17
        }
    }

    private static String name(BallSensor.BallType type) {
        switch (type) {
            case POLLEN: return "POLLEN";
            case RED_NECTAR: return "RED NECTAR";
            case BLUE_NECTAR: return "BLUE NECTAR";
            case NECTAR: return "NECTAR (color?)";   // NEW 12/17
            case UNKNOWN: return "??? unknown";
            default: return "-";
        }
    }
}