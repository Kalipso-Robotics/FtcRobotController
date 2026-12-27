package com.qualcomm.robotcore.eventloop.opmode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** A tiny stand-in with the same names as the FTC SDK, so test code looks like robot code. No hardware. */
public abstract class OpMode {
    public Telemetry telemetry;
    private long began = System.nanoTime();
    public abstract void init();
    public void start() {}
    public abstract void loop();
    public void stop() {}
    public double getRuntime() { return (System.nanoTime() - began) / 1e9; }
    public void resetRuntime() { began = System.nanoTime(); }
}
