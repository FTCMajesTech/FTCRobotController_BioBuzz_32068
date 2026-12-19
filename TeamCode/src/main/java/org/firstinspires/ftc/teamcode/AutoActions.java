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

    private final Shooter shooter;
    private final Intake intake;
    private final Vision vision;
    private final Follower follower;
    private final Vision.Alliance alliance;

    private boolean intakeRunning = false;
    private boolean shooting = false;
    private String status = "ready";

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