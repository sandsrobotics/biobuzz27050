package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

/**
 * Plain-English problems for the Driver Station. When everything works this shows NOTHING.
 * Each message says WHAT is wrong and WHICH motor / servo / setting to look at, so you can paste it as is.
 * (A wrong hardware NAME already stops INIT with the SDK's own message naming the device.)
 */
public final class Faults {
    private final Map<String, Long> badSince = new LinkedHashMap<>();
    private final Map<String, String> present = new LinkedHashMap<>();   // clears itself when the problem goes away
    private final List<String> happened = new ArrayList<>();             // one-off events, kept for the rest of the run

    /** A condition that is a problem once it has been true for {@code seconds}. The message is only built when needed. */
    public void check(String key, boolean bad, double seconds, Supplier<String> message) {
        if (!bad) { badSince.remove(key); present.remove(key); return; }
        long since = badSince.computeIfAbsent(key, k -> System.currentTimeMillis());
        if (System.currentTimeMillis() - since >= seconds * 1000.0) present.put(key, message.get());
    }

    /** Something went wrong once (e.g. a drive gave up). Shown until the OpMode ends. */
    public void note(String message) {
        if (!happened.contains(message)) happened.add(message);
        if (happened.size() > 4) happened.remove(0);
    }

    /** Adds the lines to the Driver Station. Adds nothing when all is well. */
    public void show(Telemetry telemetry) {
        for (String text : present.values()) telemetry.addLine("!! " + text);
        for (String text : happened) telemetry.addLine("!! " + text);
    }
}
