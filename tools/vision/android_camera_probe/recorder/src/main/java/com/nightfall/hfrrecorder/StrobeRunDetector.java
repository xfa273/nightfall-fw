package com.nightfall.hfrrecorder;

/**
 * Pixel 8 overhead rig, 480 x 270 preview, car facing right in the MP4.
 * The blue beacon is continuous. The three red lamps are pulsed, so require
 * repeated spatial matches, not an exact frequency in the decimated preview.
 * All times are monotonic milliseconds. Called only on the UI thread.
 */
final class StrobeRunDetector {
    enum Event { NONE, START, MOVING, STOP, NO_MOTION }
    static final int WIDTH = 480, HEIGHT = 270;
    static final int VOTES = 4, BLUE_THRESHOLD = 60;
    private static final int WINDOW = 8;
    private static final int STILL_SAMPLES = 48;
    private final int[] xs = new int[STILL_SAMPLES], ys = new int[STILL_SAMPLES];
    private final long[] times = new long[STILL_SAMPLES];
    private final boolean[] on = new boolean[WINDOW];
    private int count, next, originX, originY, moved;
    private boolean locked, recording, moving;
    private long started, quietSince = -1, previous = -1;
    private int x, y, blue;

    // Pixel 8 TextureView is rotated clockwise relative to the encoded image.
    // Read at HEIGHT x WIDTH so the LED offsets retain their original scale.
    private final int[] landscape = new int[WIDTH * HEIGHT];

    Event processPreview(int[] portrait, long ms) {
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH; x++) {
                landscape[y * WIDTH + x] = portrait[x * HEIGHT + HEIGHT - 1 - y];
            }
        }
        return process(landscape, ms);
    }

    int startX() { return originX; }
    int startY() { return originY; }
    int blueScore() { return blue; }
    boolean waitingForReturn() { return locked; }

    // Keep the original starting area across camera teardown and rearm.
    void rearm() {
        locked = recording;
        recording = moving = false;
        previous = quietSince = -1;
        next = count = moved = 0;
    }

    private static int redPeak(int[] pixels, int cx, int cy) {
        int peak = 0;
        for (int row = cy - 2; row <= cy + 2; ++row) {
            for (int col = cx - 2; col <= cx + 2; ++col) {
                int p = pixels[row * WIDTH + col];
                int r = (p >>> 16) & 255;
                if (2 * r - ((p >>> 8) & 255) - (p & 255) >= 38) {
                    peak = Math.max(peak, r);
                }
            }
        }
        return peak;
    }

    Event process(int[] pixels, long ms) {
        if (pixels.length != WIDTH * HEIGHT) throw new IllegalArgumentException("preview size");
        // Ignore borders where the car cannot fit. No per-frame allocations.
        blue = 0;
        for (int row = 20; row < HEIGHT - 20; ++row) {
            int end = row * WIDTH + WIDTH - 20;
            for (int i = row * WIDTH + 20; i < end; ++i) {
                int p = pixels[i];
                int score = (p & 255) - ((p >>> 16) & 255);
                // The blue label outside the maze has high B-R but little B-G.
                if (score > blue && (p & 255) - ((p >>> 8) & 255) >= 45) {
                    blue = score;
                    x = i % WIDTH;
                    y = row;
                }
            }
        }
        if (previous >= 0 && (ms <= previous || ms - previous > 150)) {
            count = next = 0;
            quietSince = -1;
            moved = 0;
        }
        previous = ms;
        if (recording) return track(ms);

        boolean hit = false;
        if (blue >= BLUE_THRESHOLD) {
            int front = redPeak(pixels, x + 12, y);
            int rear = Math.max(redPeak(pixels, x - 6, y - 4), redPeak(pixels, x - 6, y + 4));
            hit = front >= 105 && front <= 215 && rear >= 110;
        }
        if (locked) {
            if (hit) quietSince = -1;
            else if (quietSince < 0) quietSince = ms;
            if (quietSince >= 0 && ms - quietSince >= 600 && blue >= 70
                    && distanceSquared() <= 12 * 12) {
                locked = false;
            }
            return Event.NONE;
        }
        on[next] = hit;
        add(ms, WINDOW);
        if (count < WINDOW || !hit) return Event.NONE;
        int votes = 0;
        long first = ms;
        int lowX = x, highX = x, lowY = y, highY = y;
        for (int i = 0; i < WINDOW; ++i) {
            if (!on[i] || ms - times[i] > 400) continue;
            ++votes;
            first = Math.min(first, times[i]);
            lowX = Math.min(lowX, xs[i]);
            highX = Math.max(highX, xs[i]);
            lowY = Math.min(lowY, ys[i]);
            highY = Math.max(highY, ys[i]);
        }
        // The normal OP confirmation lights all LEDs for only 120 ms.
        if (votes < VOTES || ms - first < 140 || highX - lowX > 3 || highY - lowY > 3) {
            return Event.NONE;
        }
        originX = (lowX + highX) / 2;
        originY = (lowY + highY) / 2;
        recording = true;
        started = ms;
        count = next = 0;
        return Event.START;
    }

    private int distanceSquared() {
        int dx = x - originX, dy = y - originY;
        return dx * dx + dy * dy;
    }

    private void add(long ms, int capacity) {
        xs[next] = x;
        ys[next] = y;
        times[next] = ms;
        next = (next + 1) % capacity;
        count = Math.min(count + 1, capacity);
    }

    private Event track(long ms) {
        if (!moving && ms - started >= 6000) return Event.NO_MOTION;
        if (blue < 70) {
            moved = 0;
            return Event.NONE; // Loss of the marker is not a stop.
        }
        if (!moving) {
            if (distanceSquared() <= 100) moved = 0;
            else if (++moved >= 5) {
                moving = true;
                return Event.MOVING;
            }
            return Event.NONE;
        }
        add(ms, STILL_SAMPLES);
        int seen = 0;
        long first = ms;
        int lowX = x, highX = x, lowY = y, highY = y;
        for (int i = 0; i < count; ++i) {
            if (ms - times[i] > 780) continue;
            ++seen;
            first = Math.min(first, times[i]);
            lowX = Math.min(lowX, xs[i]);
            highX = Math.max(highX, xs[i]);
            lowY = Math.min(lowY, ys[i]);
            highY = Math.max(highY, ys[i]);
        }
        return seen >= 13 && ms - first >= 680 && highX - lowX <= 4 && highY - lowY <= 4
                ? Event.STOP : Event.NONE;
    }
}
