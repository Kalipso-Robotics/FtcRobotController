package com.qualcomm.ftccommon;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;

/** Stands in for the SDK's class, which needs a robot. */
public class FtcEventLoop {
    public OpModeManagerImpl manager;

    public OpModeManagerImpl getOpModeManager() {
        return manager;
    }
}
