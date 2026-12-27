package org.firstinspires.ftc.robotcore.internal.network;

import com.qualcomm.robotcore.robocol.Command;

/** Stands in for the SDK's class. A Driver Station is always connected. */
public class NetworkConnectionHandler {
    private static final NetworkConnectionHandler ONE = new NetworkConnectionHandler();

    public static NetworkConnectionHandler getInstance() {
        return ONE;
    }

    public boolean isPeerConnected() {
        return true;
    }

    public void sendCommand(Command command) {
    }
}
