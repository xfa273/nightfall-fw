package com.nightfall.hfrrecorder;

import java.util.Arrays;
import static com.nightfall.hfrrecorder.StrobeRunDetector.Event;

public final class StrobeRunDetectorHostTest {
    private final StrobeRunDetector detector = new StrobeRunDetector();
    private final int[] pixels = new int[480 * 270];
    private long ms;

    private Event frame(int x, boolean red) {
        Arrays.fill(pixels, 0);
        // A persistent, high B-R cyan reflection must not count as a blue lamp.
        pixels[83 * 480 + 43] = 0xff2080a0;
        int center = 160 * 480 + x;
        if (x > 0) pixels[center] = 0xff2020c8;
        if (red) {
            pixels[center + 12] = 0xffa02323;
            pixels[center - 6 + 4 * 480] = 0xffa02323;
        }
        ms += 33;
        return detector.process(pixels, ms);
    }

    private void quiet(int x, boolean red, int frames) {
        for (int i = 0; i < frames; i++) expect(frame(x, red), Event.NONE);
    }

    private static void expect(Event actual, Event expected) {
        if (actual != expected) throw new AssertionError(actual + " != " + expected);
    }

    private void start() {
        quiet(190, false, 10);
        quiet(190, true, 5);
        expect(frame(190, true), Event.START);
    }

    private void verify() {
        quiet(190, false, 20);
        quiet(190, true, 4); // OP confirmation
        ms += 200; // stale samples cannot be combined with a later flash
        quiet(190, true, 4);
        start();
        quiet(190, true, 35); // stationary before departure
        quiet(212, true, 4);
        expect(frame(212, true), Event.MOVING);
        quiet(0, false, 40); // lost marker
        for (int i = 0; i < 25; i++) expect(frame(212 + i * 3, true), Event.NONE);
        quiet(287, true, 22);
        expect(frame(287, true), Event.STOP);
        detector.rearm();
        quiet(287, true, 30); // strobe left on at goal
        quiet(287, false, 25);
        if (!detector.waitingForReturn()) throw new AssertionError("unlocked at goal");
        quiet(190, false, 2);
        if (detector.waitingForReturn()) throw new AssertionError("did not rearm");
        start();
        ms += 6000;
        expect(frame(190, false), Event.NO_MOTION);
    }

    private static void verifyPixelOrientation() {
        int[] portrait = new int[270 * 480];
        int center = 189 * 270 + 269 - 163;
        portrait[center] = 0xff2020c8;
        portrait[center + 12 * 270] = 0xffa02323;
        portrait[center - 6 * 270 - 4] = 0xffa02323;
        StrobeRunDetector d = new StrobeRunDetector();
        for (int i = 0; i < 7; i++) expect(d.processPreview(portrait, i * 33), Event.NONE);
        expect(d.processPreview(portrait, 7 * 33), Event.START);
        if (d.startX() != 189 || d.startY() != 163) throw new AssertionError("MP4 coordinates");
    }

    public static void main(String[] args) {
        verifyPixelOrientation();
        new StrobeRunDetectorHostTest().verify();
        System.out.println("StrobeRunDetectorHostTest PASS");
    }
}
