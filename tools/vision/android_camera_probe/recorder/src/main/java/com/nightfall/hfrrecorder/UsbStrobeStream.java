package com.nightfall.hfrrecorder;

import android.annotation.SuppressLint;
import android.hardware.camera2.*;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.media.MediaCodec;
import android.media.MediaCodecInfo;
import android.media.MediaFormat;
import android.net.LocalServerSocket;
import android.net.LocalSocket;
import android.os.Build;
import android.os.Handler;
import android.util.Log;
import android.util.Range;
import android.view.Surface;

import java.io.BufferedOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.Collections;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;

/** ADB localabstract only. One connection owns the camera and encoder.
 * Never block the camera callbacks on USB I/O, or spool video on the phone. */
final class UsbStrobeStream extends Thread {
    private static final String TAG = "UsbStrobe";
    private final MainActivity activity;
    private final Handler handler;
    private volatile LocalServerSocket server;
    private volatile LocalSocket client;
    private volatile boolean closed;

    UsbStrobeStream(MainActivity activity, Handler handler) {
        super(TAG);
        this.activity = activity;
        this.handler = handler;
    }

    void disconnect() {
        LocalSocket socket = client;
        if (socket != null) {
            try { socket.shutdownOutput(); } catch (IOException ignored) {}
            try { socket.close(); } catch (IOException ignored) {}
        }
    }

    void shutdown() {
        closed = true;
        disconnect();
        LocalServerSocket listener = server;
        if (listener != null) {
            try { listener.close(); } catch (IOException ignored) {}
        }
    }

    @Override public void run() {
        try (LocalServerSocket listener = new LocalServerSocket("nightfall.hfr.stream60")) {
            server = listener;
            while (!closed) {
                try (LocalSocket socket = listener.accept()) {
                    // adbd runs as shell. Do not let other apps open the camera.
                    if (closed || socket.getPeerCredentials().getUid() != 2000) continue;
                    client = socket;
                    FutureTask<Boolean> reserve = new FutureTask<>(activity::beginUsbStream);
                    activity.runOnUiThread(reserve);
                    if (!reserve.get()) continue;
                    try (Pipeline pipeline = new Pipeline()) {
                        pipeline.transfer(socket);
                    } finally {
                        activity.runOnUiThread(activity::endUsbStream);
                    }
                } catch (Exception e) {
                    if (!closed) Log.i(TAG, "Stream ended: " + e);
                } finally {
                    client = null;
                }
            }
        } catch (IOException e) {
            if (!closed) Log.e(TAG, "Cannot open USB stream", e);
        }
    }

    private final class Pipeline implements AutoCloseable {
        private final ArrayBlockingQueue<TotalCaptureResult> results = new ArrayBlockingQueue<>(90);
        private volatile boolean done;
        private CameraDevice camera;
        private MediaCodec codec;
        private Surface surface;

        private void fail(String reason) {
            if (!done) {
                Log.e(TAG, reason);
                done = true;
            }
        }

        @SuppressLint("MissingPermission") // checked in MainActivity before reserving
        private void startCamera() throws Exception {
            CameraManager manager = activity.getSystemService(CameraManager.class);
            manager.openCamera("0", new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice device) {
                    synchronized (Pipeline.this) {
                        if (done) { device.close(); return; }
                        camera = device;
                        try {
                            OutputConfiguration output = new OutputConfiguration(surface);
                            if (Build.VERSION.SDK_INT >= 33) {
                                output.setTimestampBase(OutputConfiguration.TIMESTAMP_BASE_SENSOR);
                            }
                            device.createCaptureSession(new SessionConfiguration(
                                    SessionConfiguration.SESSION_REGULAR,
                                    Collections.singletonList(output), handler::post, sessionCallback));
                        } catch (Exception e) { fail(e.toString()); }
                    }
                }
                @Override public void onDisconnected(CameraDevice device) {
                    device.close();
                    fail("camera disconnected");
                }
                @Override public void onError(CameraDevice device, int error) {
                    device.close();
                    fail("camera error " + error);
                }
            }, handler);
        }

        private final CameraCaptureSession.StateCallback sessionCallback =
                new CameraCaptureSession.StateCallback() {
            @Override public void onConfigureFailed(CameraCaptureSession s) {
                fail("1080p60 configuration failed");
            }

            @Override public void onConfigured(CameraCaptureSession s) {
                synchronized (Pipeline.this) {
                    if (done) { s.close(); return; }
                    try {
                        CaptureRequest.Builder b = camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);
                        b.addTarget(surface);
                        b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, new Range<>(60, 60));
                        b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_OFF);
                        b.set(CaptureRequest.SENSOR_FRAME_DURATION, 16_666_667L);
                        // Shorter than one 5005 us pulse interval: preserve dark frames.
                        b.set(CaptureRequest.SENSOR_EXPOSURE_TIME, 4_100_000L);
                        b.set(CaptureRequest.SENSOR_SENSITIVITY, 200);
                        b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
                        b.set(CaptureRequest.LENS_FOCUS_DISTANCE, 1.05f);
                        b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
                        b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);
                        s.setRepeatingRequest(b.build(), new CameraCaptureSession.CaptureCallback() {
                            @Override public void onCaptureCompleted(CameraCaptureSession session,
                                    CaptureRequest request, TotalCaptureResult result) {
                                if (!done && !results.offer(result)) fail("USB receiver stalled");
                            }
                        }, handler);
                    } catch (Exception e) { fail(e.toString()); }
                }
            }
        };

        void transfer(LocalSocket socket) throws Exception {
            MediaFormat format = MediaFormat.createVideoFormat(MediaFormat.MIMETYPE_VIDEO_AVC, 1920, 1080);
            format.setInteger(MediaFormat.KEY_COLOR_FORMAT,
                    MediaCodecInfo.CodecCapabilities.COLOR_FormatSurface);
            format.setInteger(MediaFormat.KEY_BIT_RATE, 24_000_000);
            format.setInteger(MediaFormat.KEY_FRAME_RATE, 60);
            format.setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, 1);
            format.setInteger(MediaFormat.KEY_MAX_B_FRAMES, 0);
            codec = MediaCodec.createEncoderByType(MediaFormat.MIMETYPE_VIDEO_AVC);
            codec.configure(format, null, null, MediaCodec.CONFIGURE_FLAG_ENCODE);
            surface = codec.createInputSurface();
            codec.start();
            startCamera();
            socket.setSoTimeout(5000);
            DataOutputStream out = new DataOutputStream(new BufferedOutputStream(socket.getOutputStream()));
            out.writeBytes("NFS1");
            MediaCodec.BufferInfo info = new MediaCodec.BufferInfo();
            byte[] data = new byte[0];
            int timeouts = 0;
            while (!closed && !done) {
                int index = codec.dequeueOutputBuffer(info, 200_000L);
                if (index < 0) {
                    if (++timeouts > 30) fail("no encoded frames");
                    continue;
                }
                timeouts = 0;
                try {
                    if (info.size == 0) continue;
                    ByteBuffer buffer = codec.getOutputBuffer(index);
                    if (data.length < info.size) data = new byte[info.size];
                    buffer.get(data, 0, info.size);
                } finally {
                    codec.releaseOutputBuffer(index, false);
                }
                TotalCaptureResult result = null;
                if ((info.flags & MediaCodec.BUFFER_FLAG_CODEC_CONFIG) == 0) {
                    // Match by sensor time, even if the encoder skipped an input.
                    long delta;
                    do {
                        result = results.poll(2, TimeUnit.SECONDS);
                        if (result == null) throw new IOException("missing capture result");
                        delta = result.get(CaptureResult.SENSOR_TIMESTAMP) - info.presentationTimeUs * 1000;
                    } while (delta < -1000);
                    if (delta > 1000) throw new IOException("timestamp mismatch ns=" + delta);
                }
                out.writeInt(info.size);
                out.writeInt(info.flags);
                out.writeLong(result == null ? 0 : result.get(CaptureResult.SENSOR_TIMESTAMP));
                out.writeInt(result == null ? 0 : result.get(CaptureResult.SENSOR_EXPOSURE_TIME).intValue());
                out.writeInt(result == null ? 0 : result.get(CaptureResult.SENSOR_SENSITIVITY));
                out.writeFloat(result == null ? 0 : result.get(CaptureResult.LENS_FOCUS_DISTANCE));
                out.write(data, 0, info.size);
                out.flush();
            }
        }

        @Override public synchronized void close() {
            done = true;
            if (camera != null) camera.close();
            if (surface != null) surface.release();
            if (codec != null) codec.release();
        }
    }
}
