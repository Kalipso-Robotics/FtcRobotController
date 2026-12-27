package com.acmerobotics.dashboard;

/** The real one needs a phone. This passes everything to the dashboard's real core. */
public final class FtcDashboard {
    public static final DashboardCore CORE = new DashboardCore();

    public static FtcDashboard getInstance() {
        return new FtcDashboard();
    }

    public void withConfigRoot(CustomVariableConsumer function) {
        CORE.withConfigRoot(function);
    }
}
