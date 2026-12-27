package com.qualcomm.robotcore.util;
/** Test stub. */
public class RobotLog {
    public static volatile String lastError = null;
    public static void setGlobalErrorMsg(String m) { lastError = m; }
}
