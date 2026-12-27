package org.firstinspires.ftc.robotcore.external;

public interface Telemetry {
    void addData(String caption, Object value);
    void addLine(String line);
    boolean update();
}
