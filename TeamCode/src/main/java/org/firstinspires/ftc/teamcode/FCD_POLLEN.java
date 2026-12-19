package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import android.annotation.SuppressLint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;   // NEW 12/18: rumble pattern
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// =====================================================================================
// NEW FILE 12/19: BACKUP TeleOp, POLLEN ONLY. Same as FCD (driving, auto-aim, automatic intake
// with the color sensor, outtake, heading reset, flowers), but SIMPLE shooting:
//   RIGHT TRIGGER (hold): auto-aim + Pollen ramp + Pollen speed (from the Limelight distance).
//     The gate opens once the flywheel is at speed and the robot is aimed. Then the transfer runs
//     at SHOOT_TRANSFER_POWER whenever the flywheel is at speed (pauses if it dips).
//     NO shot counting: hold until all the balls are out.
//   LET GO: transfer stops, gate closes GATE_CLOSE_DELAY_MS later, flywheel stops,
//     ball count resets to 0, back to intaking.
//   CIRCLE (hold): CHANGED 12/19: same as the right trigger but NO auto-aim (driver turns) and
//     the DEFAULT Pollen speed (Shooter.POLLEN_VELOCITY).
//   CROSS (hold): NEW 12/19: NECTAR override, to get rid of a Nectar picked up by accident.
//     Same as Circle (no auto-aim) but with the NECTAR ramp and the default Nectar speed
//     (Shooter.NECTAR_VELOCITY).
// =====================================================================================
@TeleOp(name="FCD_POLLEN", group="Robot")
public class FCD_POLLEN extends OpMode {
    private Follower follower;

    // CHANGED 12/18: separate limits for driving and turning (1.0 = full speed)
    public static double DRIVE_SPEED = 0.6;   // forward/back and strafe: 60% of max (was 0.8)
    // NEW 12/18: rumble pattern when the robot has 4 balls: buzz-buzz-buzz, 1 second total
    private static final Gamepad.RumbleEffect FULL_RUMBLE = new Gamepad.RumbleEffect.Builder()
            .addStep(1.0, 1.0, 250)   // both motors full, 250 ms
            .addStep(0.0, 0.0, 125)   // off
            .addStep(1.0, 1.0, 250)
            .addStep(0.0, 0.0, 125)
            .addStep(1.0, 1.0, 250)
            .build();

    public static double TURN_SPEED = 0.45;   // turning: 45% of max (was 0.6). Auto-aim has its own limit in AutoAim

    // intake and flower class
    public Intake intake;

    // shooter class
    public Shooter shooter;

    //IMU for field-centric driving
    private IMU imu;

    private double headingOffset = 0;

    // NEW 12/14: which Pedro heading counts as "forward" (away from the drivers) for each alliance.
    // Field-centric driving is set up from these at START, so no X press is needed.
    public static double RED_FORWARD_HEADING_DEG = 0;
    public static double BLUE_FORWARD_HEADING_DEG = 180;
    private boolean poseRestored = false;

    // NEW 12/14: Limelight + auto-aim (hold RIGHT TRIGGER)
    private Vision vision;
    private AutoAim autoAim;

    // NEW 12/18: automatic intake using the color sensor ball count
    private IntakeController intakeController;
    private boolean wasUnjamming = false;

    // Simple Pollen shooting
    public static double SHOOT_TRANSFER_POWER = 0.7;    // transfer while shooting
    public static double GATE_CLOSE_DELAY_MS = 300;     // after letting go: transfer stops, then the gate closes
    // NEW 12/19: PRE-SPIN. Keep the flywheel spinning at the Pollen speed (gate CLOSED) whenever the
    // robot has at least one ball, so it's already at speed when the trigger is pulled.
    // false = flywheel only spins while the trigger is held (slower, saves battery).
    public static boolean PRESPIN = true;
    private enum Shoot { IDLE, SPINNING_UP, SHOOTING, CLOSING }
    private Shoot shootState = Shoot.IDLE;
    private long closingStartMs = 0;
    private double lockedDistance = -1;


    @Override
    public void init() {
        // initialize the constants for the follower
        follower = Constants.create(hardwareMap);

        // initialize the servos
        intake = new Intake(hardwareMap);
        intake.flowerStow();

        shooter = new Shooter(hardwareMap);

        // NEW 12/18: color sensor + automatic intake
        intakeController = new IntakeController(intake, new BallSensor(hardwareMap));
        shooter.setRamp(Shooter.Ramp.POLLEN);

        // NEW 12/14: starts the Limelight (CHANGED 12/17: no tilt servo anymore)
        vision = new Vision(hardwareMap);
        autoAim = new AutoAim();

        // NEW 12/14: continue from the last saved pose (position, heading, alliance). It comes from
        // the auto that just ran, or from the last FCD run if FCD was stopped and restarted.
        // The follower was just created above, so its pose starts at zero until we set it.
        if (PoseStorage.hasPose()) {
            follower.setPose(PoseStorage.getPose());
            vision.setAlliance(PoseStorage.getAlliance());
            poseRestored = true;
            PoseStorage.clear();   // use it once only
        }


        //initialize the IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));
        imu.initialize(parameters);

        telemetry.addData("Status", "Initialized. Press Start.");
        telemetry.update();
    }






    // NEW 12/14: pick the alliance during INIT so auto-aim looks for the right tags
    @Override
    public void init_loop() {
        if (gamepad1.bWasPressed()) vision.setAlliance(Vision.Alliance.RED);
        if (gamepad1.xWasPressed()) vision.setAlliance(Vision.Alliance.BLUE);
        telemetry.addData("Alliance (Circle = red, Square = blue)", vision.getAlliance());   // CHANGED 12/18: PlayStation names
        // NEW 12/14: shows whether field-centric will come from the auto or from how the robot is placed
        if (poseRestored) {
            Pose p = follower.pose();
            telemetry.addData("Saved pose (auto or last TeleOp)", "x %.1f  y %.1f  heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        } else {
            telemetry.addLine("No saved pose: place the robot facing AWAY from the drivers");
        }
        telemetry.update();
    }

    @Override
    public void start() {
        imu.resetYaw();

        // NEW 12/14: set up field-centric automatically (X still works as a manual reset)
        double forwardDeg = (vision.getAlliance() == Vision.Alliance.RED)
                ? RED_FORWARD_HEADING_DEG : BLUE_FORWARD_HEADING_DEG;
        double forwardRad = Math.toRadians(forwardDeg);
        if (!poseRestored) {
            // No auto ran: assume the robot was placed facing away from the drivers
            follower.setHeading(forwardRad);
        }
        // Pushing the stick forward now drives toward the alliance's "forward" heading
        headingOffset = -forwardRad;
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        // Drive controls
        // X = BACKUP heading reset: point the robot straight AWAY from the drivers, then press X.
        // That direction becomes "forward" for field-centric. Use it if the saved pose is ever lost.
        if (gamepad1.xWasPressed()) {
            headingOffset = -follower.pose().heading();
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * DRIVE_SPEED,    // CHANGED 12/18
                -gamepad1.left_stick_x * DRIVE_SPEED,    // CHANGED 12/18
                -gamepad1.right_stick_x * TURN_SPEED,    // CHANGED 12/18
                follower.pose().heading(),
                headingOffset
        );
        // NEW 12/14: RIGHT TRIGGER held = auto-aim takes over turning only.
        // The driver still drives forward/back and strafes with the left stick.
        // Let go of the trigger to cancel and get normal turning back.
        vision.update();
        boolean aiming = gamepad1.right_trigger > 0.3;   // RIGHT TRIGGER: aim + shoot Pollen
        if (aiming) {
            autoAim.update(follower, vision);
            if (autoAim.hasTarget()) {
                powers = new DrivePowers(powers.forward(), powers.strafe(), autoAim.turnPower(follower));
            }
            // Drive directly (not driveOrHold) so the robot doesn't lock in place while aiming
            follower.manual(powers);
        } else {
            autoAim.reset();
            ManualDrive.driveOrHold(follower, powers);
        }
        follower.update();
        Pose robotPose = follower.pose();

        // LEFT TRIGGER (held) = OUTTAKE everything (gate open, intake + transfer + flywheel reverse).
        // When let go: gate closes, flywheel stops, ball count resets to 0.
        boolean unjam = gamepad1.left_trigger > 0.3;
        if (unjam) {
            shootState = Shoot.IDLE;
            shooter.setUnjam(true);
            shooter.openGate();
        } else if (wasUnjamming) {
            shooter.setUnjam(false);
            shooter.stop();
            shooter.closeGate();
            intakeController.resetCount();
        }
        wasUnjamming = unjam;

        // ---- Simple Pollen shooting (right trigger) ----
        // NEW 12/19: CIRCLE (held) = MANUAL shoot: same as the right trigger but NO auto-aim (driver
        // turns) and the DEFAULT Pollen speed (Shooter.POLLEN_VELOCITY, no Limelight distance).
        boolean nectarShoot = gamepad1.a && !aiming;                     // NEW 12/19: CROSS = Nectar override
        boolean manualShoot = (gamepad1.b || nectarShoot) && !aiming;     // both manual buttons: no aim, default speed
        Shooter.Ramp ballType = nectarShoot ? Shooter.Ramp.NECTAR : Shooter.Ramp.POLLEN;
        boolean shootHeld = aiming || manualShoot;
        boolean aimedOk = manualShoot || (aiming && autoAim.hasTarget() && autoAim.isAimed(follower));
        long now = System.currentTimeMillis();
        if (!unjam) {
            switch (shootState) {
                case IDLE:
                    if (shootHeld) { shootState = Shoot.SPINNING_UP; lockedDistance = -1; }
                    else if (PRESPIN && intakeController.getCount() > 0) {
                        // NEW 12/19: pre-spin with the gate closed (speed follows the distance if tags are seen)
                        shooter.setForBall(Shooter.Ramp.POLLEN, vision.hasTarget() ? vision.getTargetDistanceIn() : -1);
                    } else {
                        shooter.stop();
                    }
                    break;
                case SPINNING_UP:
                    if (!shootHeld) { if (!PRESPIN) shooter.stop(); shooter.closeGate(); shootState = Shoot.IDLE; break; }
                    if (manualShoot) lockedDistance = -1;                                    // NEW 12/19: default speed
                    else if (vision.hasTarget()) lockedDistance = vision.getTargetDistanceIn();   // speed follows distance
                    shooter.setForBall(ballType, lockedDistance);                // CHANGED 12/19: Pollen or Nectar
                    if (shooter.isReady() && shooter.isRampReady() && aimedOk) {
                        shooter.openGate();                                       // speed now LOCKED
                        shootState = Shoot.SHOOTING;
                    }
                    break;
                case SHOOTING:
                    shooter.setForBall(ballType, lockedDistance);
                    if (!shootHeld) { shootState = Shoot.CLOSING; closingStartMs = now; }
                    break;
                case CLOSING:
                    if (now - closingStartMs >= GATE_CLOSE_DELAY_MS) {
                        shooter.closeGate();
                        shooter.stop();
                        intakeController.resetCount();                            // driver held until empty
                        shootState = Shoot.IDLE;
                    }
                    break;
            }
        }
        boolean shootingActive = shootState != Shoot.IDLE;
        boolean feeding = shootState == Shoot.SHOOTING && shooter.isGateOpen() && shooter.isReady();
        shooter.setFeeding(false);   // no shot counting here

        // The intake runs AUTOMATICALLY (color sensor count, stops at 4). LEFT BUMPER = reset the count.
        if (gamepad1.leftBumperWasPressed()) intakeController.resetCount();
        intakeController.update(false, unjam, shootingActive, false, !shooter.isGateOpen());
        if (feeding) intake.setTransferPower(SHOOT_TRANSFER_POWER);   // transfer only while at speed
        if (intakeController.justBecameFull()) gamepad1.runRumbleEffect(FULL_RUMBLE);

        // Y = flower intake servos (hold to deploy, release to stow)
        if (gamepad1.y) {
            intake.flowerActive();
        } else {
            intake.flowerStow();
        }

        shooter.update();

        // NEW 12/14: keep saving the pose, so restarting FCD mid-match continues from here.
        // Backup if the pose is ever lost: point the robot away from the drivers and press Square.
        PoseStorage.save(follower.pose(), vision.getAlliance());

        telemetry.addData("BALLS", "%d/%d%s", intakeController.getCount(), IntakeController.MAX_BALLS,
                intakeController.isFull() ? "   FULL" : "");
        telemetry.addData("INTAKE", intakeController.getMode());
        telemetry.addData("SHOOTER", unjam ? "OUTTAKE (everything)" : shootState.toString() + (shootState == Shoot.IDLE ? "" : nectarShoot ? "  (NECTAR, no aim)" : manualShoot ? "  (MANUAL, no aim)" : ""));
        if (shootState == Shoot.SPINNING_UP) {
            StringBuilder waiting = new StringBuilder();
            if (!shooter.isReady()) waiting.append(String.format("SPEED %.0f/%.0f  ",
                    shooter.getFilteredVelocity(), shooter.getTargetVelocity()));
            if (!shooter.isRampReady()) waiting.append("RAMP  ");
            if (!aimedOk) waiting.append(autoAim.hasTarget()
                    ? String.format("AIM %.1f deg off (need %.1f)", Math.abs(Math.toDegrees(autoAim.getHeadingErrorRad(follower))), AutoAim.AIM_TOLERANCE_DEG)
                    : "AIM - no tags seen");
            telemetry.addData("WAITING FOR", waiting.length() == 0 ? "nothing - opening" : waiting.toString());
        }
        if (shootingActive) {
            telemetry.addData("SHOT", "%s  %.0f/%.0f  gate %s  %s   speed from %s",
                    shooter.getRamp() == Shooter.Ramp.NECTAR ? "NECTAR" : "Pollen", shooter.getVelocity(), shooter.getTargetVelocity(),
                    shooter.isGateOpen() ? "OPEN" : "closed", feeding ? "feeding" : "waiting",
                    lockedDistance >= 0 ? String.format("%.0f in", lockedDistance) : "fixed (no tags)");
        }

        telemetry.addData("CAMERA", vision.hasTarget()
                ? String.format("sees tags, %.0f in", vision.getTargetDistanceIn()) : "NO TAGS");
        telemetry.addData("ROBOT", "%s  x %.1f  y %.1f  heading %.0f", vision.getAlliance(),
                robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading()));
        telemetry.update();
    }

    // NEW 12/14: stop the Limelight when the OpMode ends
    @Override
    public void stop() {
        vision.stop();
        intakeController.stop();   // NEW 12/18
        shooter.stop();            // NEW 12/18
        shooter.update();
        shooter.closeGate();
    }
}