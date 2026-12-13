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


    @Override
    public void init() {
        // initialize the constants for the follower
        follower = Constants.create(hardwareMap);

        // initialize the servos
        intake = new Intake(hardwareMap);
        intake.flowerStow();

        shooter = new Shooter(hardwareMap);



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






    @Override
    public void start() {
        imu.resetYaw();

    }

    @Override
    public void loop() {
        // drive controls
       /* double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        follower.manual(forward, lateral, turn);
        follower.update(); */

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_x * maxSpeed,
                gamepad1.left_stick_y * maxSpeed,
                -gamepad1.right_stick_x * maxSpeed,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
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
        telemetry.update();
    }
}