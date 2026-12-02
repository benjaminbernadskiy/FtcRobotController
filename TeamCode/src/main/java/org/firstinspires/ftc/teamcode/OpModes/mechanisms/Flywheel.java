//package org.firstinspires.ftc.teamcode.OpModes.mechanisms;
//
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//
///**
// * Flywheel mechanism with PID control.
// * Smooths RPM readings and avoids jerky power jumps.
// */
//public class Flywheel {
//
//    private DcMotor master;    // The motor we read RPM from
//    private DcMotor follower;  // The motor we mirror power to
//    private double TPR;        // Ticks per revolution
//
//    // ===== PID constants =====
//    private double kp = 0.001;  // Proportional gain
//    private double ki = 0;     // Integral gain
//    private double kd = 0; // Small derivative for damping
//    private double taperThreshold = 150; // Optional taper
//
//    private double maxI = 0.3;  // Integral clamp
//    private double minI = -0.3;
//
//    // ===== EMA filters =====
//    private double alpha = 0.15;      // RPM smoothing
//    private double derivAlpha = 0.1; // Derivative smoothing
//
//    // ===== Internal state =====
//    private double filteredRPM = 0;
//    private double filteredDeriv = 0;
//    private double integral = 0;
//    private double lastRPM = 0;
//
//    private int lastPos = 0;
//    private long lastTime = 0;
//
//    private double targetRPM = 1000;
//
//    public Flywheel(DcMotor master, DcMotor follower, double ticksPerRev) {
//        this.master = master;
//        this.follower = follower;
//        this.TPR = ticksPerRev;
//
//        this.master.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        master.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        follower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//
//        lastPos = master.getCurrentPosition();
//        lastTime = System.nanoTime();
//    }
//
//    /** Sets the target RPM */
//    public void setTargetRPM(double rpm) {
//        this.targetRPM = rpm;
//    }
//
//    /** Returns the filtered RPM */
//    public double getRPM() {
//        return filteredRPM;
//    }
//
//    /** Call this in a loop to update PID control */
//    public void update() {
//        // ===== Calculate RPM =====
//        int currentPos = master.getCurrentPosition();
//        long currentTime = System.nanoTime();
//        int deltaPos = currentPos - lastPos;
//        double dt = (currentTime - lastTime) / 1e9;
//        if (dt < 1e-5) dt = 1e-5;
//
//        double rps = (deltaPos / TPR) / dt;
//        double rpm = rps * 60; // Convert to RPM
//
//        lastPos = currentPos;
//        lastTime = currentTime;
//
//        // ===== EMA filter =====
//        filteredRPM += alpha * (rpm - filteredRPM);
//
//        // ===== PID =====
//        double error = targetRPM - filteredRPM;
//
//        integral += error * dt;
//        if (integral > maxI) integral = maxI;
//        if (integral < minI) integral = minI;
//
//        double rawDeriv = (filteredRPM - lastRPM) / dt;
//        filteredDeriv += derivAlpha * (rawDeriv - filteredDeriv);
//        lastRPM = filteredRPM;
//
//        double dTerm = -kd * filteredDeriv;
//        double output = kp * error + ki * integral + dTerm;
//
//        // Optional taper
//        if (taperThreshold > 0) {
//            double absError = Math.abs(error);
//            if (absError < taperThreshold) output *= absError / taperThreshold;
//        }
//
//        // Clamp output safely
//        if (targetRPM > 0) {
//            output = Math.max(0.35, Math.min(1.0, output));
//        } else {
//            output = 0;
//        }
//
//        // Apply to both motors
//        master.setPower(output);
//        follower.setPower(output);
//    }
//
//    /** Stops the flywheel completely */
//    public void stop() {
//        master.setPower(0);
//        follower.setPower(0);
//        integral = 0;
//        filteredRPM = 0;
//        filteredDeriv = 0;
//        lastRPM = 0;
//    }
//}
package org.firstinspires.ftc.teamcode.OpModes.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Flywheel {

    private DcMotor master;
    private DcMotor follower;
    private double TPR;

    private static final double MAX_RPM = 6000.0;

    private double kP = 0.0003;
    private double kI = 0.00005;
    private double kD = 0.0001;
    private double kF = 1.0 / MAX_RPM;

    // ===== Integral clamp =====
    private double maxI = 0.15;

    private double alpha      = 0.5;  // RPM filter  higher = less lag
    private double derivAlpha = 0.15;  // derivative filter

    private double filteredRPM   = 0;
    private double filteredDeriv = 0;
    private double integral      = 0;
    private double lastRPM       = 0;

    private int  lastPos  = 0;
    private long lastTime = 0;

    private double targetRPM = 0;

    public Flywheel(DcMotor master, DcMotor follower, double ticksPerRev) {
        this.master   = master;
        this.follower = follower;
        this.TPR      = ticksPerRev;

        master.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        follower.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.master.setDirection(DcMotorSimple.Direction.REVERSE);

        master.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        lastPos  = master.getCurrentPosition();
        lastTime = System.nanoTime();
    }

    public void setTargetRPM(double rpm) {
        this.targetRPM = rpm;
    }

    public double getRPM() {
        return filteredRPM;
    }

    public void update() {
        int  currentPos  = master.getCurrentPosition();
        long currentTime = System.nanoTime();

        int    deltaPos = currentPos - lastPos;
        double dt       = (currentTime - lastTime) / 1e9;
        if (dt < 1e-5) dt = 1e-5;

        double rpm = (deltaPos / TPR / dt) * 60.0;

        lastPos  = currentPos;
        lastTime = currentTime;

        filteredRPM += alpha * (rpm - filteredRPM);

        if (targetRPM <= 0) {
            stop();
            return;
        }

        double error = targetRPM - filteredRPM;

        integral += error * dt;
        integral  = Math.max(-maxI / kI, Math.min(maxI / kI, integral)); // clamp before multiply

        double rawDeriv = (filteredRPM - lastRPM) / dt;
        filteredDeriv  += derivAlpha * (rawDeriv - filteredDeriv);
        lastRPM         = filteredRPM;

        double ff     = kF * targetRPM;
        double pid    = kP * error + kI * integral - kD * filteredDeriv;
        double output = ff + pid;

        output = Math.max(0.0, Math.min(1.0, output));

        master.setPower(output);
        follower.setPower(output);
    }

    public void stop() {
        master.setPower(0);
        follower.setPower(0);
        integral      = 0;
        filteredRPM   = 0;
        filteredDeriv = 0;
        lastRPM       = 0;
    }
}