package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    // ---- Names from your robot configuration ----
    public static String INTAKE_NAME = "intake";
    public static String TRANSFER_NAME = "transfer";
    public static String FR_FLOWER_NAME = "FRflower";   // control hub
    public static String FL_FLOWER_NAME = "FLflower";   // expansion hub

    // ---- Main intake power ----
    public static double IN_POWER = 0.45;     // CHANGED 12/18: was 0.70, then 0.50. Slower so two Pollen side by side show a gap
    public static double OUT_POWER = -1.0;

    // ---- Transfer power ----
    public static double TRANSFER_POWER = 1.0;   // 100%

    // ---- PLACEHOLDER servo positions: each servo has its own, find them by testing ----
    public static double FR_STOWED = 0.95;
    public static double FL_STOWED = 0.05;
    public static double FR_ACTIVE = 0.6;
    public static double FL_ACTIVE = 0.4;

    private DcMotor intakeMotor;
    private DcMotor transferMotor;
    private Servo frFlower;
    private Servo flFlower;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        transferMotor = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        frFlower = hardwareMap.get(Servo.class, FR_FLOWER_NAME);
        flFlower = hardwareMap.get(Servo.class, FL_FLOWER_NAME);

        // Flip either one if it spins the wrong way
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ---- Main intake motor ----
    public void setPower(double power) {
        intakeMotor.setPower(power);
    }

    public void in() {
        setPower(IN_POWER);
    }

    public void out() {
        setPower(OUT_POWER);
    }

    public void stop() {
        setPower(0);
    }

    // ---- Transfer motor ----
    public void setTransferPower(double power) {
        transferMotor.setPower(power);
    }

    public void transferOn() {
        setTransferPower(TRANSFER_POWER);
    }

    public void transferOff() {
        setTransferPower(0);
    }

    // ---- Flower intake servos ----
    public void flowerActive() {
        setFlowerPosition(FR_ACTIVE, FL_ACTIVE);
    }

    public void flowerStow() {
        setFlowerPosition(FR_STOWED, FL_STOWED);
    }

    /** Right and left servos can be set to different positions. */
    public void setFlowerPosition(double posR, double posL) {
        frFlower.setPosition(posR);
        flFlower.setPosition(posL);
    }
}