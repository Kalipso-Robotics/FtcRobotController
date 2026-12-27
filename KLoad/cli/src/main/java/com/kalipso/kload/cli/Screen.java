package com.kalipso.kload.cli;

/**
 * What a push shows on the laptop: four steps, then one block with the result. Plain ASCII, because
 * Android Studio and Windows consoles don't agree on more. The log has the exact words.
 */
final class Screen {
    private static final String RULE = "------------------------------------------------------------";
    private static final String FAILED = "PUSH FAILED. Your new code is not running. Robot says failed: ", REFUSED = FAILED.replace("failed: ", "refused: ");
    private static final String NONE = ". No team code runs now";

    private Screen() {
    }

    /** One line for something {@link Deploy} says. Results are left to {@link #failed}. */
    static String step(String said) {
        if (said.startsWith("sending ")) return "[2/4] S" + said.substring(1);
        if (said.equals("restarting the robot app")) return "[3/4] Restarting the robot app. This can take half a minute";
        if (said.equals("trial")) return "[4/4] New code started. Watching it for 10 s";
        if (said.equals("confirmed") || said.startsWith("failed") || said.startsWith("refused") || said.startsWith("replaced")) return null;
        return "      " + said;
    }

    /** For logs that must not be used as they are. */
    static String badLogs(int code, String message) {
        return block(code == Deploy.FAILED ? "DO NOT USE THESE LOGS" : "LOGS NOT CONFIRMED", "Why", message);
    }

    static String success(String id, long seconds) {
        return block("SUCCESS", "Robot", "Runs your new code, " + id.substring(0, 12), "Time", seconds + " s");
    }

    /** @param code the exit code. Only 1 means that this code surely does not run. */
    static String failed(int code, String message) {
        String title = code == Deploy.FAILED ? "PUSH FAILED" : "NOT CONFIRMED";
        if (message.startsWith(REFUSED)) {
            String why = message.substring(REFUSED.length());
            // After a storage error a restart may still start it, and the reason says so.
            return why.contains("restart") ? block(title, "Why", why) : block(title, "Why", why, "Robot", "Not changed by this push");
        }
        if (message.startsWith(FAILED) && message.endsWith(NONE)) {
            return block(title, "Why", message.substring(FAILED.length(), message.length() - NONE.length()),
                    "Robot", "Runs no team code. The Driver Station lists KLOAD PUSH FAILED", "Next", "Fix it and push again, or do a normal install");
        }
        return block(title, "Why", message);
    }

    static String block(String title, String... rows) {
        StringBuilder b = new StringBuilder("\n" + RULE + "\nKLOAD: " + title + "\n" + RULE + "\n");
        for (int i = 0; i < rows.length; i += 2) {
            int at = 8;
            b.append(String.format("%-8s", rows[i]));
            if (rows[i].equals("Folder")) { // In one piece, to copy.
                b.append(rows[i + 1]).append('\n');
                continue;
            }
            for (String word : rows[i + 1].trim().split("\\s+")) {
                if (at > 8 && at + word.length() > 78) {
                    b.append("\n        ");
                    at = 8;
                }
                b.append(at > 8 ? " " : "").append(word);
                at += word.length() + 1;
            }
            b.append('\n');
        }
        return b.append(RULE).toString();
    }
}
