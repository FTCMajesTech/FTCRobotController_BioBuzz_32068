package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    // ---- Names from your robot configuration ----
    public static String FR_FLOWER_NAME = "FRflower";   // control hub
    public static String FL_FLOWER_NAME = "FLflower";   // expansion hub

    // ---- PLACEHOLDER servo positions: each servo has its own, find them by testing ----
    public static double FR_STOWED = 0.45;
    public static double FL_STOWED = 0.55;
    public static double FR_ACTIVE = 0.0;
    public static double FL_ACTIVE = 1.0;
    public Servo frFlower;
    public Servo flFlower;

    public Intake(HardwareMap hardwareMap) {
        frFlower = hardwareMap.get(Servo.class, FR_FLOWER_NAME);
        flFlower = hardwareMap.get(Servo.class, FL_FLOWER_NAME);
    }

    // ---- Flower intake servos ----
    public void flowerActive() {
        setFlowerPosition(FR_ACTIVE, FL_ACTIVE);
    }

    public void flowerStow() {
        setFlowerPosition(FR_STOWED, FL_STOWED);
    }


    public void setFlowerPosition(double posR, double posL) {
        frFlower.setPosition(posR);
        flFlower.setPosition(posL);
    }
}