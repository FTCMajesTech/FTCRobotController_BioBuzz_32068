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

    // NEW 12/14: Limelight + auto-aim (hold RIGHT TRIGGER)
    private Vision vision;
    private AutoAim autoAim;


    @Override
    public void init() {
        // initialize the constants for the follower
        follower = Constants.create(hardwareMap);

        // initialize the servos
        intake = new Intake(hardwareMap);
        intake.flowerStow();

        shooter = new Shooter(hardwareMap);

        // NEW 12/14: starts the Limelight and moves the camera tilt servo to the aim position
        vision = new Vision(hardwareMap);
        autoAim = new AutoAim();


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
        telemetry.update();
    }

    @Override
    public void start() {
        imu.resetYaw();

    }

    @Override
    public void loop() {
        // Drive controls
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

        // A = main intake and transfer together at 100% (hold to run)
        if (gamepad1.a) {
            intake.in();
            intake.transferOn();
        } else {
            intake.stop();
            intake.transferOff();
        }

        // Y = flower intake servos (hold to deploy, release to stow)
        if (gamepad1.y) {
            intake.flowerActive();
        } else {
            intake.flowerStow();
        }

        if (gamepad1.b) {
            shooter.spinUp();
        } else {
            shooter.stop();
        }
        shooter.update();

        // Telemetry Data of robot position and heading
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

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
    }
}