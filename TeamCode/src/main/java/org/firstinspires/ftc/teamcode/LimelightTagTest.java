package org.firstinspires.ftc.teamcode;

// =====================================================================================
// NEW FILE 12/14: test OpMode for the Limelight AprilTag setup and the tilt servo.
// =====================================================================================

import android.annotation.SuppressLint;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * CONTROLS (gamepad 1)
 *   During INIT:  B = red alliance,  X = blue alliance
 *   Dpad up/down .... tilt the camera up/down a step (hold LEFT BUMPER for tiny steps)
 *
 * The robot does not drive in this OpMode. Push it around by hand.
 *
 * WHAT TO DO
 *   1. Point the robot at the HIVE. Tilt the camera until our upward CELL's tags are near
 *      the middle of the image. Write down "Tilt servo" and put it in Vision.TILT_AIM.
 *   2. Try close, medium and far spots you'd shoot from. Note where tags drop out of view.
 *   3. Measure the real distance with a tape measure at a few spots and compare to
 *      "Target distance" (lens to tags, straight line).
 */
@TeleOp(name = "LimelightTagTest", group = "Tuning")
public class LimelightTagTest extends OpMode {

    private Vision vision;

    @Override
    public void init() {
        vision = new Vision(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.bWasPressed()) vision.setAlliance(Vision.Alliance.RED);
        if (gamepad1.xWasPressed()) vision.setAlliance(Vision.Alliance.BLUE);
        telemetry.addData("Alliance (B = red, X = blue)", vision.getAlliance());
        telemetry.update();
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        // ---- Tilt adjustment ----
        double step = gamepad1.left_bumper ? 0.002 : 0.01;
        // CHANGED 12/14: dpad was backwards. Lower servo number = camera up, so use tiltBy().
        if (gamepad1.dpadUpWasPressed()) vision.tiltBy(step);
        if (gamepad1.dpadDownWasPressed()) vision.tiltBy(-step);

        vision.update();

        // ---- Chosen target ----
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Tilt servo", "%.3f", vision.getTilt());
        telemetry.addLine();
        if (vision.hasTarget()) {
            int base = vision.getTargetCellBaseId();
            telemetry.addData("TARGET CELL", "tags %d-%d  (%d of 4 seen)", base, base + 3, vision.getTargetTagsSeen());
            telemetry.addData("Target tx (left/right)", "%.1f deg", vision.getTargetTxDeg());
            telemetry.addData("Target ty (up/down)", "%.1f deg", vision.getTargetTyDeg());
            telemetry.addData("Target distance", "%.1f in", vision.getTargetDistanceIn());
        } else {
            telemetry.addLine("TARGET CELL: none of our tags in view");
        }
        telemetry.addData("Result age", "%.0f ms", vision.getStalenessMs());

        // ---- Every tag the Limelight sees (including the other alliance's) ----
        telemetry.addLine();
        telemetry.addLine("All tags seen:");
        LLResult result = vision.getLastResult();
        if (result == null) {
            telemetry.addLine("  no result yet (check the Limelight is plugged in and named \"limelight\")");
        } else if (!result.isValid()) {
            telemetry.addLine("  result not valid (no tags in view, or wrong pipeline)");
        } else {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags == null || tags.isEmpty()) {
                telemetry.addLine("  none");
            } else {
                for (LLResultTypes.FiducialResult tag : tags) {
                    double d = Vision.tagDistanceInches(tag);
                    telemetry.addLine(String.format("  ID %d   tx %.1f   ty %.1f   dist %s",
                            tag.getFiducialId(),
                            Vision.tagTx(tag),   // CHANGED 12/14: corrected for the upside-down camera
                            Vision.tagTy(tag),
                            d > 0 ? String.format("%.1f in", d) : "no 3D"));
                }
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
    }
}