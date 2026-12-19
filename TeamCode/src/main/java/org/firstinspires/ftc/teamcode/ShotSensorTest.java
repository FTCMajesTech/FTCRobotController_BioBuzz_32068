package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// =====================================================================================
// NEW FILE 12/19: test for the SHOT SENSOR (REV 2m Distance Sensor looking across the
// gate line through the mirrored gate slot). Config name: "shotsensor".
//
// Goal: see what the sensor reads with the gate CLOSED, gate OPEN and empty, and while a
// ball PASSES through the gate. Then we pick a "ball there" distance.
//
// CONTROLS
//   Cross (A) ........ gate open / closed
//   Circle (B) ....... flywheel on / off
//   Triangle (Y) ..... CHANGED 12/19: switch POLLEN / NECTAR (ramp + flywheel speed)
//   Right trigger .... transfer pushes balls (same feed power as FCD)
//   Dpad up .......... CHANGED 12/19: freeze / unfreeze the raw readings line
//   Dpad left/right .. NEW 12/19: far readings in a row needed for "ball gone" (fewer / more)
//   Back ............. clear everything
//
// CHANGED 12/19: every ball the sensor sees is RECORDED in a list that stays on the screen
// (closer than BALL_CM = ball). A ball is only "gone" after GONE_READINGS far readings in a row,
// so a hole lining up with the sensor (one far reading) doesn't split one ball into two.
// =====================================================================================

@TeleOp(name = "ShotSensorTest", group = "Test")
public class ShotSensorTest extends OpMode {

    public static String SENSOR_NAME = "shotsensor";
    public static double BALL_CM = 6.0;        // NEW 12/19: closer than this = ball (empty ~10, ball ~2)
    public static int GONE_READINGS = 4;       // CHANGED 12/19: was 2.        // NEW 12/19: far readings in a row before the ball counts as gone

    // NEW 12/19: one recorded ball
    private static class Seen {
        String type; double minCm; int readings; int holes; double ms; double gapMs;
    }
    private final java.util.ArrayList<Seen> seen = new java.util.ArrayList<>();
    private Seen current = null;
    private int farInRow = 0;
    private long ballStartMs = 0, lastBallEndMs = 0;
    private boolean frozen = false;
    private Shooter.Ramp mode = Shooter.Ramp.NECTAR;

    private DistanceSensor sensor;
    private Shooter shooter;
    private Intake intake;

    private boolean flywheelOn = false;
    private double lastValue = -1;
    private long lastChangeMs = 0;
    private double avgUpdateMs = 0;
    private double minCm = 999, maxCm = 0;
    private long lastLoopMs = 0;
    private final StringBuilder trace = new StringBuilder();

    @Override
    public void init() {
        sensor = hardwareMap.get(DistanceSensor.class, SENSOR_NAME);
        shooter = new Shooter(hardwareMap);
        shooter.setForBall(Shooter.Ramp.NECTAR);
        shooter.stop();
        intake = new Intake(hardwareMap);
        telemetry.addLine("Shot sensor test ready. Mount the sensor, then press Start.");
    }

    @Override
    public void loop() {
        long now = System.currentTimeMillis();
        double loopMs = lastLoopMs == 0 ? 0 : now - lastLoopMs;
        lastLoopMs = now;

        // ---- Controls ----
        if (gamepad1.aWasPressed()) shooter.setGate(!shooter.isGateOpen());
        if (gamepad1.bWasPressed()) flywheelOn = !flywheelOn;
        if (gamepad1.backWasPressed()) {
            minCm = 999; maxCm = 0; trace.setLength(0);
            seen.clear(); current = null; farInRow = 0; lastBallEndMs = 0;
        }
        if (gamepad1.yWasPressed()) mode = (mode == Shooter.Ramp.NECTAR) ? Shooter.Ramp.POLLEN : Shooter.Ramp.NECTAR;
        if (gamepad1.dpadUpWasPressed()) frozen = !frozen;
        if (gamepad1.dpadRightWasPressed()) GONE_READINGS++;                              // NEW 12/19
        if (gamepad1.dpadLeftWasPressed()) GONE_READINGS = Math.max(1, GONE_READINGS - 1);
        if (flywheelOn) shooter.setForBall(mode);
        else { shooter.setRamp(mode); shooter.stop(); }
        shooter.update();

        if (gamepad1.right_trigger > 0.3) intake.setTransferPower(IntakeController.SHOOT_TRANSFER_POWER);
        else intake.transferOff();

        // ---- Sensor ----
        double cm = sensor.getDistance(DistanceUnit.CM);
        if (cm != lastValue) {                          // a NEW reading arrived
            if (lastChangeMs != 0) {
                double gap = now - lastChangeMs;
                avgUpdateMs = avgUpdateMs == 0 ? gap : 0.9 * avgUpdateMs + 0.1 * gap;
            }
            lastChangeMs = now;
            lastValue = cm;
            if (!frozen) {
                trace.append(String.format("%.1f ", cm));
                if (trace.length() > 400) trace.delete(0, trace.length() - 400);   // keep the newest
            }
            recordBall(cm, now);   // NEW 12/19
        }
        minCm = Math.min(minCm, cm);
        maxCm = Math.max(maxCm, cm);

        // ---- Screen ----
        telemetry.addData("MODE (Triangle)", mode);   // NEW 12/19
        telemetry.addData("GONE AFTER (dpad L/R)", "%d far readings in a row (~%.0f ms)", GONE_READINGS, GONE_READINGS * avgUpdateMs);
        telemetry.addData("DISTANCE", "%.1f cm  %s", cm, current != null ? "<- BALL" : "");
        telemetry.addData("New reading every", "%.0f ms   (loop %.0f ms)", avgUpdateMs, loopMs);
        telemetry.addData("Closest / farthest", "%.1f / %.1f cm   (Back = clear)", minCm, maxCm);
        telemetry.addData("Gate (Cross)", shooter.isGateOpen() ? "OPEN" : "closed");
        telemetry.addData("Flywheel (Circle)", flywheelOn ? String.format("ON  %.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity()) : "off");
        // NEW 12/19: the recorded balls (newest first)
        telemetry.addLine();
        telemetry.addLine("BALLS SEEN: " + seen.size() + "   (Back = clear)");
        for (int i = seen.size() - 1; i >= Math.max(0, seen.size() - 8); i--) {
            Seen b = seen.get(i);
            telemetry.addLine(String.format("#%d %s  closest %.1f  readings %d  holes %d  %.0f ms  %s",
                    i + 1, b.type, b.minCm, b.readings, b.holes, b.ms,
                    b.gapMs > 0 ? String.format("(+%.2f s)", b.gapMs / 1000.0) : ""));
        }
        telemetry.addLine();
        telemetry.addLine("RAW READINGS" + (frozen ? " (FROZEN, dpad up)" : " (dpad up = freeze)") + ":");
        telemetry.addLine(trace.toString());
        telemetry.update();
    }

    /** NEW 12/19: called once per NEW sensor reading. Tracks balls passing the gate line. */
    private void recordBall(double cm, long now) {
        boolean near = cm < BALL_CM;
        if (current == null) {
            if (near) {                                   // a ball arrived
                current = new Seen();
                current.type = mode == Shooter.Ramp.POLLEN ? "Pollen" : "Nectar";
                current.minCm = cm;
                current.readings = 1;
                current.gapMs = lastBallEndMs == 0 ? 0 : now - lastBallEndMs;
                ballStartMs = now;
                farInRow = 0;
            }
            return;
        }
        if (near) {
            if (farInRow > 0) current.holes += farInRow;  // short far blip inside the ball = a hole
            farInRow = 0;
            current.readings++;
            current.minCm = Math.min(current.minCm, cm);
        } else {
            farInRow++;
            if (farInRow >= GONE_READINGS) {             // really gone
                current.ms = now - ballStartMs;
                seen.add(current);
                current = null;
                lastBallEndMs = now;
                farInRow = 0;
            }
        }
    }

    @Override
    public void stop() {
        shooter.stop();
        shooter.update();
        shooter.closeGate();
        intake.transferOff();
    }
}