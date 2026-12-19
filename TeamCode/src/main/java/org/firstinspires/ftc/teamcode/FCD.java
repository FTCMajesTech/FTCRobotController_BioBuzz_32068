package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name="FCD", group="Robot")
public class FCD extends OpMode {
    private Follower follower;

    double maxSpeed = 1.0;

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
        telemetry.addData("Alliance (B = red, X = blue)", vision.getAlliance());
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
                -gamepad1.left_stick_y * maxSpeed,
                -gamepad1.left_stick_x * maxSpeed,
                -gamepad1.right_stick_x * maxSpeed,
                follower.pose().heading(),
                headingOffset
        );
        // NEW 12/14: RIGHT TRIGGER held = auto-aim takes over turning only.
        // The driver still drives forward/back and strafes with the left stick.
        // Let go of the trigger to cancel and get normal turning back.
        vision.update();
        boolean aiming = gamepad1.right_trigger > 0.3;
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

        // CHANGED 12/18: the intake now runs AUTOMATICALLY (A no longer runs it).
        //   LEFT BUMPER (held) ... manual OUTTAKE override (intake + transfer reverse)
        //   RIGHT BUMPER (held) .. manual INTAKE override (runs even when full)
        //   DPAD DOWN ............ reset the ball count to 0
        //   CIRCLE / B (held) .... shooter on. CHANGED 12/18: feeds ONE BALL AT A TIME (the transfer
        //                          pauses after each shot until the flywheel is back to speed)
        if (gamepad1.dpadDownWasPressed()) intakeController.resetCount();
        boolean feedNow = shooter.isGateOpen() && shooter.canFeed();     // NEW 12/18
        intakeController.update(gamepad1.right_bumper, gamepad1.left_bumper, gamepad1.b, feedNow);
        if (intakeController.justBecameFull()) gamepad1.rumble(500);   // NEW 12/18: buzz at 4 balls

        // Y = flower intake servos (hold to deploy, release to stow)
        if (gamepad1.y) {
            intake.flowerActive();
        } else {
            intake.flowerStow();
        }

        // CHANGED 12/18: CIRCLE (b) held = spin up. The gate opens once the flywheel is at speed
        // and the ramp has finished moving, then STAYS open until Circle is let go
        // (so it never closes on a ball that's going through).
        if (gamepad1.b) {
            shooter.spinUp();
            if (shooter.isReady() && shooter.isRampReady()) shooter.openGate();
        } else {
            shooter.stop();
            shooter.closeGate();
        }
        shooter.update();

        // Telemetry Data of robot position and heading
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

        // NEW 12/14: keep saving the pose, so restarting FCD mid-match continues from here.
        // Backup if the pose is ever lost: point the robot away from the drivers and press X.
        PoseStorage.save(follower.pose(), vision.getAlliance());

        // NEW 12/18: ball count telemetry
        telemetry.addLine();
        telemetry.addData("BALLS", "%d / %d %s", intakeController.getCount(), IntakeController.MAX_BALLS,
                intakeController.isFull() ? "  FULL" : "");
        telemetry.addData("Intake mode", intakeController.getMode());
        telemetry.addData("Gate", shooter.isGateOpen() ? "OPEN" : "closed");   // NEW 12/18
        telemetry.addData("Feed", shooter.isFeedPaused() ? "PAUSED (recovering)" : (feedNow ? "feeding" : "waiting"));   // NEW 12/18

        // NEW 12/14: auto-aim telemetry
        telemetry.addLine();
        telemetry.addData("Alliance", vision.getAlliance());
        telemetry.addData("Sees CELL", vision.hasTarget());
        telemetry.addData("Target tx", "%.1f deg", vision.getTargetTxDeg());
        telemetry.addData("Target distance", "%.1f in", vision.getTargetDistanceIn());
        telemetry.addData("Aiming (R trigger)", aiming);
        if (aiming) {
            telemetry.addData("Aim has target", autoAim.hasTarget());
            telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(autoAim.getHeadingErrorRad(follower)));
            telemetry.addData("AIMED", autoAim.isAimed(follower));
        }
        telemetry.update();
    }

    // NEW 12/14: stop the Limelight when the OpMode ends
    @Override
    public void stop() {
        vision.stop();
        intakeController.stop();   // NEW 12/18
    }
}