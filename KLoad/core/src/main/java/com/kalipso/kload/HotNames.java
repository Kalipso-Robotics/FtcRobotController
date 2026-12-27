package com.kalipso.kload;

import java.util.HashSet;
import java.util.Set;

/** Which classes come from the bundle and which from the installed app. */
public final class HotNames {
    /** Never replaced, whatever the settings say. K Dash and the SDK live here. */
    private static final String[] NEVER = {"org.ksuite", "com.kalipso.kload", "com.qualcomm", "com.acmerobotics",
        "org.firstinspires.ftc.robotcore", "org.firstinspires.ftc.robotcontroller", "org.firstinspires.ftc.ftccommon",
        "java", "javax", "kotlin", "android", "androidx", "dalvik"};
    private final String[] packages;
    private final Set<String> kept = new HashSet<String>();

    /** Usually just org.firstinspires.ftc.teamcode. */
    public HotNames(String... packages) {
        this.packages = packages.clone();
        for (String p : packages) {
            if (p.isEmpty()) throw new IllegalArgumentException("the hot package is empty");
            for (String n : NEVER) {
                if ((n + ".").startsWith(p + ".") || (p + ".").startsWith(n + ".")) {
                    throw new IllegalArgumentException("the hot package " + p + " would replace " + n + ". Use the team's own package");
                }
            }
        }
    }

    /**
     * Always use the installed copy of this class and the classes inside it. The SDK takes some
     * classes from the install, such as hardware drivers, so a second copy would not match. The build
     * finds them and the team classes they use.
     */
    public void keep(String className) {
        kept.add(className);
    }

    /** True for every class of the team, also one that stays as installed. */
    public boolean isTeam(String className) {
        for (String p : packages) if (className.startsWith(p + ".")) return true;
        return false;
    }

    /**
     * True if the class must come from the bundle. If it is not there, that is an error: falling
     * back to the installed copy would quietly run a class the team already deleted.
     */
    public boolean isHot(String className) {
        for (String p : packages) {
            if (!className.startsWith(p + ".")) continue;
            for (String k : kept) {
                if (className.equals(k) || className.startsWith(k + "$")) return false;
            }
            return true;
        }
        return false;
    }
}
