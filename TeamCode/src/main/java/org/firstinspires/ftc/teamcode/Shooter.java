package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;   // NEW 12/17: ramp servo
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


/**
 * Flywheel shooter with own velocity control.
 *
 * Motor: goBILDA 5000 series 6000 RPM (1:1). The encoder gives 28 ticks per revolution,
 * so full speed is about 6000 / 60 * 28 = 2800 ticks/sec at 12 V with no load.
 * All speeds in this class are in encoder ticks per second.
 *
 * How the control works (every loop):
 *   power = (kS + kV * target) * (12 V / battery voltage)   <- feedforward: the power we expect to need
 *         + kP * (target - actual)                         <- feedback: fixes what feedforward missed
 *
 * The 12 V / battery voltage part keeps shots the same as the battery drains.
 *
 * IMPORTANT: call update() once every loop, or the motor will not change power.
 * Tune kS, kV and kP with the ShooterTuner OpMode, then copy the numbers in here.
 */
public class Shooter {
    // ---- Hardware ----
    public static String SHOOTER_NAME = "shooter";

    // ---- Motor facts ----
    public static final double TICKS_PER_REV = 28.0;
    public static final double FREE_SPEED = 2800;     // ticks/sec, no load, 12 V. Real max under load is lower.

    // ---- Default speed (used by spinUp() until the Limelight distance table exists) ----
    public static double DEFAULT_VELOCITY = 1650;     // CHANGED 12/18: no longer used by spinUp(). See POLLEN/NECTAR_VELOCITY.

    // NEW 12/18: ---- Speed for each ball type (measured from one test spot) ----
    // Pollen is lighter and grips fully at its ramp position, so it needs a lower speed.
    // Later these become distance -> speed tables (one per ball) using the Limelight.
    public static double NECTAR_VELOCITY = 1250;      // ticks/sec, with RAMP_NECTAR
    public static double POLLEN_VELOCITY = 1130;      // ticks/sec, with RAMP_POLLEN

    // NEW 12/18: ---- Braking ----
    // When switching from Nectar speed down to Pollen speed, the heavy flywheel would take a long
    // time to coast down. If it's more than BRAKE_THRESHOLD too fast, apply a little reverse power.
    public static boolean USE_BRAKING = true;
    public static double BRAKE_THRESHOLD = 50;        // ticks/sec above target before braking starts
    public static double BRAKE_POWER = 0.2;           // how hard to brake (0 to 1). Keep this gentle.

    // NEW: ---- Control gains (TUNE THESE with ShooterTuner) ----
    public static double kS = 0.08;                    // power needed just to get the wheel turning (friction)
    public static double kV = 0.0004424;       // power per tick/sec. Starting guess; ShooterTuner measures it.
    public static double kP = 0.0032;                 // extra power per tick/sec of error
    public static final double NOMINAL_VOLTAGE = 12.0;

    // NEW: ---- "Ready to shoot" check (replaces READY_VELOCITY) ----
    public static double READY_TOLERANCE = 50;        // ticks/sec: how close to target counts as "at speed"
    public static double READY_TIME_MS = 100;         // must stay in the band this long before isReady() is true

    // NEW: ---- Shot detection (for tuning stats) ----
    public static double SHOT_DIP = 150;              // a drop this far below target while ready counts as a shot

    // NEW 12/17: ---- Ramp servo (sets the gap for Pollen or Nectar) ----
    public static String RAMP_SERVO_NAME = "shooterramp";  // CHANGED 12/18: renamed in the config (was "limeservo")
    public static double RAMP_POLLEN = 0.44;             // CHANGED 12/18: tuned (0.45 slipped and was inconsistent)
    public static double RAMP_NECTAR = 0.69;             // tuned 12/18
    public static double RAMP_MOVE_MS = 250;             // time allowed for the servo to finish moving. Tune it down later.
    public enum Ramp { POLLEN, NECTAR }

    // NEW 12/18: ---- Gate servo (holds balls back until it's time to shoot) ----
    // Both positions start at 0.5 so nothing moves until you tune them in ShooterTuner.
    public static String GATE_SERVO_NAME = "gate";       // name in the robot config
    public static double GATE_CLOSED = 0.5;              // TUNE: blocks the balls
    public static double GATE_OPEN = 0.5;                // TUNE: lets the balls through

    // ---- Internals ----
    private static final double VELOCITY_FILTER = 0.5;   // 0 = no smoothing, closer to 1 = more smoothing (ready check only)
    private static final double VOLTAGE_READ_MS = 250;   // reading battery voltage is slow, so only do it 4x a second

    private final DcMotorEx motor;
    private final HardwareMap hardwareMap;

    private double targetVelocity = 0;
    private double velocity = 0;            // latest raw reading
    private double filteredVelocity = 0;    // smoothed reading, used for isReady()
    private double power = 0;
    private double voltage = NOMINAL_VOLTAGE;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime inBandTimer = new ElapsedTime();
    private boolean inBand = false;

    // Shot stats: how far speed dropped when a ball went through, and how long it took to recover
    private final ElapsedTime recoveryTimer = new ElapsedTime();
    private boolean recovering = false;
    private double currentDipMin = 0;
    private double lastShotMinVelocity = 0;
    private double lastRecoveryMs = 0;
    private int shotCount = 0;

    public Shooter(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        motor = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);   // same as before
        // CHANGED: was RUN_USING_ENCODER. We do the velocity control ourselves, so turn off the hub's built-in velocity PID.
        // The encoder still reads normally in this mode.
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT lets the flywheel coast down instead of slamming to a stop.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        readVoltage();
        voltageTimer.reset();

        // NEW 12/17: ramp servo. Starts at the NECTAR position (the bigger gap) for safety:
        // a Pollen in the Nectar gap just shoots weak, but a Nectar in the Pollen gap can jam.
        // NOTE: the servo moves to this position at INIT.
        rampServo = hardwareMap.get(Servo.class, RAMP_SERVO_NAME);
        setRamp(Ramp.NECTAR);

        // NEW 12/18: gate starts CLOSED. NOTE: the gate servo moves at INIT.
        gateServo = hardwareMap.get(Servo.class, GATE_SERVO_NAME);
        closeGate();
    }

    // ================= Gate (NEW 12/18) =================

    private Servo gateServo;
    private boolean gateOpen = false;

    public void openGate() { setGate(true); }
    public void closeGate() { setGate(false); }

    public void setGate(boolean open) {
        gateOpen = open;
        gateServo.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }

    /** Re-send the gate position. Use after changing GATE_OPEN or GATE_CLOSED live. */
    public void refreshGate() { setGate(gateOpen); }

    public boolean isGateOpen() { return gateOpen; }

    // ================= Ramp (NEW 12/17) =================

    private Servo rampServo;
    private Ramp ramp = null;
    private final ElapsedTime rampTimer = new ElapsedTime();

    /** Move the ramp for a ball type. Does nothing if it's already there. */
    public void setRamp(Ramp newRamp) {
        if (newRamp == ramp) return;
        ramp = newRamp;
        rampServo.setPosition(newRamp == Ramp.POLLEN ? RAMP_POLLEN : RAMP_NECTAR);
        rampTimer.reset();
    }

    public void rampForPollen() { setRamp(Ramp.POLLEN); }
    public void rampForNectar() { setRamp(Ramp.NECTAR); }

    /** NEW 12/18: set BOTH the ramp and the flywheel speed for a ball type. Call update() every loop. */
    public void setForBall(Ramp ball) {
        setRamp(ball);
        setTargetVelocity(speedFor(ball));
    }

    /** NEW 12/18: the flywheel speed for a ball type. */
    public static double speedFor(Ramp ball) {
        return ball == Ramp.POLLEN ? POLLEN_VELOCITY : NECTAR_VELOCITY;
    }

    /** NEW 12/17: re-send the current ramp position. Use after changing RAMP_POLLEN or RAMP_NECTAR live. */
    public void refreshRamp() {
        if (ramp == null) return;
        rampServo.setPosition(ramp == Ramp.POLLEN ? RAMP_POLLEN : RAMP_NECTAR);
    }

    public Ramp getRamp() { return ramp; }

    /** True once the ramp has had RAMP_MOVE_MS to finish its last move. Don't shoot before this. */
    public boolean isRampReady() {
        return rampTimer.milliseconds() >= RAMP_MOVE_MS;
    }

    // ================= Commands =================

    /** NEW: Set the flywheel target speed in ticks/sec. 0 means off. Call update() every loop. */
    public void setTargetVelocity(double ticksPerSecond) {
        double newTarget = Range.clip(ticksPerSecond, 0, FREE_SPEED);
        // A big target change means we are no longer "at speed"
        if (Math.abs(newTarget - targetVelocity) > READY_TOLERANCE) {
            inBand = false;
            recovering = false;
        }
        targetVelocity = newTarget;
    }

    /** Spin to the default speed. */
    public void spinUp() {
        // CHANGED 12/18: spin to the speed for whichever ball the ramp is set for
        setTargetVelocity(speedFor(ramp == null ? Ramp.NECTAR : ramp));
    }

    /** KEPT from the old version so existing code still works. Same as setTargetVelocity(). */
    public void setShooterVelocity(double ticksPerSecond) {
        setTargetVelocity(ticksPerSecond);
    }

    /** KEPT from the old version. Same as getVelocity(). */
    public double getShooterVelocity() {
        return getVelocity();
    }

    /** Turn the flywheel off. It coasts down. */
    public void stop() {
        setTargetVelocity(0);
    }

    // ================= Run every loop =================

    /** NEW: Runs the velocity control. Call exactly once per loop. */
    public void update() {
        velocity = motor.getVelocity();
        filteredVelocity = VELOCITY_FILTER * filteredVelocity + (1 - VELOCITY_FILTER) * velocity;

        if (voltageTimer.milliseconds() >= VOLTAGE_READ_MS) {
            readVoltage();
            voltageTimer.reset();
        }

        if (targetVelocity <= 0) {
            power = 0;
            motor.setPower(0);
            inBand = false;
            recovering = false;
            return;
        }

        double feedforward = (kS + kV * targetVelocity) * (NOMINAL_VOLTAGE / voltage);
        double feedback = kP * (targetVelocity - velocity);
        if (USE_BRAKING && velocity > targetVelocity + BRAKE_THRESHOLD) {
            // NEW 12/18: well over target (e.g. just switched Nectar -> Pollen): brake gently
            power = -BRAKE_POWER;
        } else {
            // Normal: only push forward, never reverse
            power = Range.clip(feedforward + feedback, 0, 1);
        }
        motor.setPower(power);

        boolean wasReady = isReady();
        updateReady();
        updateShotStats(wasReady);
    }

    /**
     * NEW: Spin the motor at a fixed power with no speed control.
     * Only for the kV test in ShooterTuner. update() takes over again on the next call.
     */
    public void runOpenLoop(double rawPower) {
        velocity = motor.getVelocity();
        filteredVelocity = VELOCITY_FILTER * filteredVelocity + (1 - VELOCITY_FILTER) * velocity;
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_MS) {
            readVoltage();
            voltageTimer.reset();
        }
        power = Range.clip(rawPower, 0, 1);
        motor.setPower(power);
        inBand = false;
    }

    // ================= Status =================

    /** CHANGED: True once the flywheel has stayed within READY_TOLERANCE of the target for READY_TIME_MS. */
    public boolean isReady() {
        return targetVelocity > 0 && inBand && inBandTimer.milliseconds() >= READY_TIME_MS;
    }

    // NEW: status getters
    public double getTargetVelocity() { return targetVelocity; }
    public double getVelocity() { return velocity; }
    public double getFilteredVelocity() { return filteredVelocity; }
    public double getError() { return targetVelocity - velocity; }
    public double getPower() { return power; }
    public double getVoltage() { return voltage; }

    public double getRpm() { return ticksPerSecToRpm(velocity); }
    public double getTargetRpm() { return ticksPerSecToRpm(targetVelocity); }

    // NEW: shot stats
    /** Lowest speed during the last detected shot. */
    public double getLastShotMinVelocity() { return lastShotMinVelocity; }
    /** Time from the speed dropping (ball going through) until isReady() was true again. */
    public double getLastRecoveryMs() { return lastRecoveryMs; }
    public int getShotCount() { return shotCount; }
    public void resetShotStats() {
        shotCount = 0;
        lastShotMinVelocity = 0;
        lastRecoveryMs = 0;
        recovering = false;
    }

    public static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec / TICKS_PER_REV * 60.0;
    }

    public static double rpmToTicksPerSec(double rpm) {
        return rpm / 60.0 * TICKS_PER_REV;
    }

    // ================= Helpers (all NEW) =================

    private void updateReady() {
        boolean nowInBand = Math.abs(targetVelocity - filteredVelocity) <= READY_TOLERANCE;
        if (nowInBand && !inBand) {
            inBandTimer.reset();   // just entered the band: start the hold timer
        }
        inBand = nowInBand;
    }

    private void updateShotStats(boolean wasReady) {
        // A ball going through drags the speed down well below the target.
        // Only count it if we were at speed just before, so spinning up from rest isn't counted as a shot.
        if (!recovering && wasReady && velocity < targetVelocity - SHOT_DIP) {
            recovering = true;
            currentDipMin = velocity;
            recoveryTimer.reset();
        }
        if (recovering) {
            currentDipMin = Math.min(currentDipMin, velocity);
            if (isReady()) {
                recovering = false;
                shotCount++;
                lastShotMinVelocity = currentDipMin;
                lastRecoveryMs = recoveryTimer.milliseconds();
            }
        }
    }

    private void readVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) {
                lowest = Math.min(lowest, v);
            }
        }
        // If nothing reports a sensible voltage, assume 12 V instead of dividing by zero.
        voltage = (lowest == Double.POSITIVE_INFINITY || lowest < 6) ? NOMINAL_VOLTAGE : lowest;
    }
}