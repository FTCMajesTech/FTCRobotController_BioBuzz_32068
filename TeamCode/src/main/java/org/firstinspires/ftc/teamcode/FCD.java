package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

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

@TeleOp(name="FCD", group="Robot")
public class FCD extends OpMode {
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
    // NEW 12/18: the whole shooting process on the right trigger
    private ShootSequence shootSequence;
    private boolean wasUnjamming = false;   // NEW 12/18
    // NEW 12/18: live tuning with the dpad (left/right = pick, up/down = change)
    private int tunePick = 0;               // 0 = max feed pulse, 1 = pause between balls, 2 = transfer feed power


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
        shootSequence = new ShootSequence(shooter, intakeController);   // NEW 12/18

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
        // CHANGED 12/18: auto-aim turns the robot for ALL three shoot buttons
        boolean shootAuto = gamepad1.right_trigger > 0.3;   // shoot, each ball with its own setting
        boolean shootNectar = gamepad1.a;                    // CROSS: shoot everything as NECTAR
        boolean shootPollen = gamepad1.b;                    // CIRCLE: shoot everything as POLLEN
        boolean aiming = shootAuto || shootNectar || shootPollen;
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

        // CHANGED 12/18: SHOOTING (hold, all of them aim first), see ShootSequence.java:
        //   RIGHT TRIGGER ........ each ball with its own Pollen/Nectar setting (from the color sensor)
        //   CROSS (a) ............ every ball with the NECTAR setting (manual, if the sensor got it wrong)
        //   CIRCLE (b) ........... every ball with the POLLEN setting (manual, if the sensor got it wrong)
        //   aim -> ramp + speed -> gate opens when ready AND aimed -> one ball at a time ->
        //   when empty: gate closes, flywheel stops, back to intaking.
        // The intake runs AUTOMATICALLY:
        //   LEFT BUMPER .......... reset the ball count to 0
        //   (CHANGED 12/18: the manual intake override was removed)
        // CHANGED 12/18: LEFT TRIGGER (held) = the ONE OUTTAKE (was right bumper; the plain
        // intake-only outtake was removed). Gate opens, intake + transfer reverse at full speed,
        // flywheel runs backward, so EVERYTHING comes out, including a ball stuck above the gate.
        // Stops shooting. When let go: gate closes, flywheel stops, ball count resets to 0.
        boolean unjam = gamepad1.left_trigger > 0.3;
        if (unjam) {
            shootSequence.cancel();
            shooter.setUnjam(true);
            shooter.openGate();
        } else if (wasUnjamming) {
            shooter.setUnjam(false);
            shooter.stop();
            shooter.closeGate();
            intakeController.resetCount();
        }
        wasUnjamming = unjam;

        boolean shootHeld = aiming;
        boolean aimedOk = aiming && autoAim.hasTarget() && autoAim.isAimed(follower);
        // CHANGED 12/18: Cross / Circle force one ball setting for the whole volley
        Shooter.Ramp forced = shootAuto ? null : (shootNectar ? Shooter.Ramp.NECTAR : (shootPollen ? Shooter.Ramp.POLLEN : null));
        double distanceIn = vision.hasTarget() ? vision.getTargetDistanceIn() : -1;   // NEW 12/19: speed from distance
        if (!unjam) shootSequence.update(shootHeld, aimedOk, forced, distanceIn);   // paused during unjam

        if (gamepad1.leftBumperWasPressed()) intakeController.resetCount();   // CHANGED 12/18: was dpad down
        intakeController.update(false, unjam,   // CHANGED 12/18: the left-trigger outtake reverses everything
                shootSequence.isActive(), shootSequence.feedNow(), !shooter.isGateOpen());
        if (intakeController.justBecameFull()) gamepad1.runRumbleEffect(FULL_RUMBLE);   // CHANGED 12/18: 1 s pattern at 4 balls

        // NEW 12/18: LIVE TUNING on the dpad. LEFT/RIGHT pick, UP/DOWN change.
        // Changes only last until the robot restarts: write the final numbers into the code.
        if (gamepad1.dpadRightWasPressed()) tunePick = (tunePick + 1) % 3;
        if (gamepad1.dpadLeftWasPressed()) tunePick = (tunePick + 2) % 3;
        int tuneDir = gamepad1.dpadUpWasPressed() ? 1 : (gamepad1.dpadDownWasPressed() ? -1 : 0);
        if (tuneDir != 0) {
            if (tunePick == 0) Shooter.MAX_FEED_MS = Math.max(50, Shooter.MAX_FEED_MS + 25 * tuneDir);        // Shooter.java
            if (tunePick == 1) Shooter.MIN_PAUSE_MS = Math.max(50, Shooter.MIN_PAUSE_MS + 25 * tuneDir);      // Shooter.java
            if (tunePick == 2) IntakeController.SHOOT_TRANSFER_POWER = Math.max(0.1, Math.min(1.0,
                    IntakeController.SHOOT_TRANSFER_POWER + 0.05 * tuneDir));                                // IntakeController.java
        }

        // Y = flower intake servos (hold to deploy, release to stow)
        if (gamepad1.y) {
            intake.flowerActive();
        } else {
            intake.flowerStow();
        }

        // CHANGED 12/18: Circle no longer shoots. The shooter is run by shootSequence (right trigger).
        shooter.update();

        // NEW 12/14: keep saving the pose, so restarting FCD mid-match continues from here.
        // Backup if the pose is ever lost: point the robot away from the drivers and press Square.
        PoseStorage.save(follower.pose(), vision.getAlliance());

        // CHANGED 12/18: SHORT telemetry - one line per thing, extra lines only when they matter
        telemetry.addData("BALLS", "%d/%d  [%s]%s", intakeController.getCount(), IntakeController.MAX_BALLS,
                intakeController.getBallList(), intakeController.isFull() ? "   FULL" : "");   // P = Pollen, N = Nectar, first = next shot
        telemetry.addData("INTAKE", intakeController.getMode());
        telemetry.addData("SHOOTER", unjam ? "OUTTAKE (everything)" : shootSequence.getState().toString()
                + (shootSequence.getForced() == null ? "" : "  (all " + shootSequence.getForced() + ")"));

        // Only while spinning up: exactly what the gate is still waiting for
        if (shootSequence.getState() == ShootSequence.State.SPINNING_UP) {
            StringBuilder waiting = new StringBuilder();
            if (!shooter.isReady()) waiting.append(String.format("SPEED %.0f/%.0f  ",
                    shooter.getFilteredVelocity(), shooter.getTargetVelocity()));
            if (!shooter.isRampReady()) waiting.append("RAMP  ");
            if (!aimedOk) waiting.append(autoAim.hasTarget()
                    ? String.format("AIM %.1f deg off (need %.1f)", Math.abs(Math.toDegrees(autoAim.getHeadingErrorRad(follower))), AutoAim.AIM_TOLERANCE_DEG)
                    : "AIM - no tags seen");
            telemetry.addData("WAITING FOR", waiting.length() == 0 ? "nothing - opening" : waiting.toString());
        }
        // Only while shooting: ball setting, speed, gate, feed
        if (shootSequence.isActive()) {
            telemetry.addData("SPEED FROM", shootSequence.getDistanceUsed() >= 0
                    ? String.format("%.0f in", shootSequence.getDistanceUsed()) : "fixed (no tags)");   // NEW 12/19
            telemetry.addData("SHOT", "%s  %.0f/%.0f  gate %s  %s  left %d",
                    shooter.getRamp() == Shooter.Ramp.POLLEN ? "Pollen" : "Nectar",
                    shooter.getVelocity(), shooter.getTargetVelocity(),
                    shooter.isGateOpen() ? "OPEN" : "closed",
                    shooter.isFeedPaused() ? "paused" : (shootSequence.feedNow() ? "feeding" : "-"),
                    Math.max(0, shootSequence.getPulsesLeft()));

        }

        // NEW 12/18: how the last ball's feed pulse ended (stays on screen after the volley)
        if (shooter.getShotsFired() > 0) {
            telemetry.addData("LAST BALL", "%s after %.0f ms, then paused %.0f ms",
                    shooter.wasLastShotSeen() ? "shot seen" : "TIMER (no dip)",
                    shooter.getLastFeedMs(), shooter.getLastPauseMs());
        }
        // NEW 12/18: live tuning line (">" = picked)
        telemetry.addData("TUNE (dpad)", "%sfeed %.0f ms  %spause %.0f ms  %spower %.2f",
                tunePick == 0 ? ">" : "", Shooter.MAX_FEED_MS,
                tunePick == 1 ? ">" : "", Shooter.MIN_PAUSE_MS,
                tunePick == 2 ? ">" : "", IntakeController.SHOOT_TRANSFER_POWER);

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