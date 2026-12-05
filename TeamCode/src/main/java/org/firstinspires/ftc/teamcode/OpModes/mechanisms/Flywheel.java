package org.firstinspires.ftc.teamcode.OpModes.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Flywheel {

    private DcMotor master;
    private DcMotor follower;
    private double TPR;

    private static final double MAX_RPM = 6000.0;
    private static final double MIN_SAMPLE_SECONDS = 0.02;

    private double kP = 0.00045;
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

        // Use direct motor power on both motors. The encoder still supplies RPM feedback.
        master.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        follower.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.master.setDirection(DcMotorSimple.Direction.REVERSE);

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

        if (!Double.isFinite(targetRPM) || targetRPM <= 0) {
            stop();
            lastPos = currentPos;
            lastTime = currentTime;
            return;
        }

        int    deltaPos = currentPos - lastPos;
        double dt       = (currentTime - lastTime) / 1e9;
        if (dt < MIN_SAMPLE_SECONDS) {
            return;
        }

        double rpm = (deltaPos / TPR / dt) * 60.0;

        lastPos  = currentPos;
        lastTime = currentTime;

        filteredRPM += alpha * (rpm - filteredRPM);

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
