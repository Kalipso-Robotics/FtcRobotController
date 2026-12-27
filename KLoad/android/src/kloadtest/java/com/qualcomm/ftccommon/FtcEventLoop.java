package com.qualcomm.ftccommon;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;

/** Stands in for the SDK's class, which needs a robot. No manager means no OpMode is running. */
public class FtcEventLoop {
    public OpModeManagerImpl getOpModeManager() {
        return null;
    }
}
