package com.espnow.livevideo;

import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import android.os.Process;
import android.os.SystemClock;
import android.util.Log;

import java.nio.charset.StandardCharsets;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

/** Blocking USB bulk-IN reader for the ESP32-C6 USB-Serial/JTAG video bridge. */
public final class UsbVideoReader {
    private static final String TAG = "EspNowVideo";

    public interface Listener {
        void onFrame(VideoProtocol.Frame frame);
        void onError(String message);
    }

    private final UsbManager usbManager;
    private final UsbDevice device;
    private final Listener listener;
    private final AtomicBoolean running = new AtomicBoolean(false);
    private final AtomicLong frameCount = new AtomicLong();
    private final VideoProtocol.Sink sink;
    private Thread thread;
    private volatile UsbDeviceConnection connection;
    private volatile UsbEndpoint bulkOut;
    private final Object writeLock = new Object();
    private volatile String lastError = "";

    public UsbVideoReader(UsbManager usbManager, UsbDevice device, Listener listener) {
        this.usbManager = usbManager;
        this.device = device;
        this.listener = listener;
        this.sink = frame -> {
            long count = frameCount.incrementAndGet();
            if (count <= 3 || (count % 60) == 0) {
                Log.i(TAG, "USB frame #" + count + " id=" + frame.frameId + " bytes=" + frame.frameLen
                        + " rssi=" + frame.rssi + " ch=" + frame.channel + " fps_x10=" + frame.fpsX10);
            }
            listener.onFrame(frame);
        };
    }

    public String getLastError() {
        return lastError;
    }

    public boolean isRunning() {
        return running.get();
    }

    public UsbDevice getDevice() {
        return device;
    }

    public boolean start() {
        if (running.get()) return true;
        Log.i(TAG, "USB start device=" + device.getDeviceName()
                + " vid=0x" + Integer.toHexString(device.getVendorId())
                + " pid=0x" + Integer.toHexString(device.getProductId())
                + " interfaces=" + device.getInterfaceCount());

        UsbInterface dataInterface = null;
        UsbEndpoint bulkIn = null;
        for (int i = 0; i < device.getInterfaceCount(); i++) {
            UsbInterface intf = device.getInterface(i);
            for (int e = 0; e < intf.getEndpointCount(); e++) {
                UsbEndpoint ep = intf.getEndpoint(e);
                if (ep.getType() == UsbConstants.USB_ENDPOINT_XFER_BULK
                        && ep.getDirection() == UsbConstants.USB_DIR_IN) {
                    if (bulkIn == null || intf.getId() == 1) {
                        dataInterface = intf;
                        bulkIn = ep;
                    }
                }
            }
        }
        if (dataInterface == null || bulkIn == null) {
            lastError = "受信バルクエンドポイントが見つかりません";
            Log.e(TAG, "USB " + lastError);
            return false;
        }
        UsbEndpoint bulkOutFound = null;
        for (int e = 0; e < dataInterface.getEndpointCount(); e++) {
            UsbEndpoint ep = dataInterface.getEndpoint(e);
            if (ep.getType() == UsbConstants.USB_ENDPOINT_XFER_BULK
                    && ep.getDirection() == UsbConstants.USB_DIR_OUT) {
                bulkOutFound = ep;
                break;
            }
        }
        Log.i(TAG, "USB chosen interface=" + dataInterface.getId()
                + " in=0x" + Integer.toHexString(bulkIn.getAddress())
                + " out=" + (bulkOutFound == null ? "none" : "0x" + Integer.toHexString(bulkOutFound.getAddress()))
                + " maxPacket=" + bulkIn.getMaxPacketSize());

        UsbDeviceConnection conn = usbManager.openDevice(device);
        if (conn == null) {
            lastError = "USB デバイスを開けませんでした";
            Log.e(TAG, "USB " + lastError + " (openDevice returned null)");
            return false;
        }
        boolean claimed = conn.claimInterface(dataInterface, true);
        Log.i(TAG, "USB claimInterface(if=" + dataInterface.getId() + ", force=true)=" + claimed);
        if (!claimed) {
            lastError = "USB データインターフェースを占有できませんでした";
            conn.close();
            return false;
        }

        for (UsbEndpoint ep : new UsbEndpoint[] { bulkIn, bulkOutFound }) {
            if (ep == null) continue;
            try {
                int r = conn.controlTransfer(0x02, 0x01, 0, ep.getAddress(), null, 0, 100);
                Log.i(TAG, "USB clear halt ep=0x" + Integer.toHexString(ep.getAddress()) + " result=" + r);
            } catch (RuntimeException e) {
                Log.w(TAG, "USB clear halt failed: " + e);
            }
        }

        // Best-effort CDC-ACM line setup for hosts that expect DTR/RTS and 115200 8N1.
        try {
            int r1 = conn.controlTransfer(0x21, 0x22, 0x0003, 0, null, 0, 100);
            byte[] lineCoding = { 0x00, (byte) 0xC2, 0x01, 0x00, 8, 1, 0 };
            int r2 = conn.controlTransfer(0x21, 0x20, 0, 0, lineCoding, lineCoding.length, 100);
            Log.i(TAG, "USB CDC line setup result: lineState=" + r1 + " lineCoding=" + r2);
        } catch (RuntimeException e) {
            Log.w(TAG, "USB CDC line setup exception: " + e);
        }

        connection = conn;
        bulkOut = bulkOutFound;
        boolean viewerOnOk = sendViewerCommand("viewer on");
        Log.i(TAG, "USB viewer ON notification=" + viewerOnOk);
        sendViewerCommand("viewer show");
        final UsbEndpoint endpoint = bulkIn;
        running.set(true);
        thread = new Thread(() -> readLoop(endpoint), "usb-video-rx");
        thread.start();
        return true;
    }

    private boolean sendViewerCommand(String command) {
        UsbDeviceConnection conn = connection;
        UsbEndpoint out = bulkOut;
        if (conn == null || out == null) return false;
        byte[] bytes = (command + "\n").getBytes(StandardCharsets.US_ASCII);
        synchronized (writeLock) {
            try {
                int written = conn.bulkTransfer(out, bytes, bytes.length, 200);
                return written == bytes.length;
            } catch (RuntimeException e) {
                Log.w(TAG, "viewer command failed: " + command + " -> " + e);
                return false;
            }
        }
    }

    private static String hex(byte[] b, int n) {
        int count = Math.min(n, 32);
        StringBuilder sb = new StringBuilder(count * 3);
        for (int i = 0; i < count; i++) {
            sb.append(String.format("%02x", b[i] & 0xFF));
            if (i + 1 < count) sb.append(' ');
        }
        return sb.toString();
    }

    private void readLoop(UsbEndpoint endpoint) {
        Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_DISPLAY);
        VideoProtocol.FrameParser parser = new VideoProtocol.FrameParser();
        byte[] chunk = new byte[16 * 1024];
        String error = null;
        long totalBytes = 0;
        int readCalls = 0;
        int emptyCalls = 0;
        long lastLogMs = SystemClock.elapsedRealtime();
        long lastHeartbeatMs = lastLogMs;
        Log.i(TAG, "USB readLoop started");
        try {
            while (running.get()) {
                int n = connection.bulkTransfer(endpoint, chunk, chunk.length, 200);
                readCalls++;
                if (n > 0) {
                    if (totalBytes == 0) {
                        Log.i(TAG, "USB first rx n=" + n + " bytes=[" + hex(chunk, n) + "]");
                    }
                    totalBytes += n;
                    parser.feed(chunk, 0, n, sink);
                    emptyCalls = 0;
                } else {
                    emptyCalls++;
                    if (n < 0 && (emptyCalls <= 3 || (emptyCalls % 50) == 0)) {
                        Log.w(TAG, "USB bulkTransfer n=" + n + " calls=" + readCalls
                                + " bytes=" + totalBytes);
                    }
                }
                long nowMs = SystemClock.elapsedRealtime();
                if (nowMs - lastHeartbeatMs >= 1000L) {
                    lastHeartbeatMs = nowMs;
                    if (!sendViewerCommand("viewer on")) {
                        Log.w(TAG, "viewer heartbeat failed");
                    }
                }
                if (nowMs - lastLogMs >= 2000L) {
                    Log.i(TAG, "USB rx stats bytes=" + totalBytes + " calls=" + readCalls
                            + " frames=" + frameCount.get() + " emptyCalls=" + emptyCalls);
                    lastLogMs = nowMs;
                }
            }
        } catch (RuntimeException e) {
            error = "USB 読み取りエラー: " + e;
            Log.e(TAG, error, e);
            if (running.get()) {
                // delivered below
            }
        } finally {
            boolean unexpected = running.getAndSet(false);
            try {
                connection.close();
            } catch (RuntimeException ignored) {
            }
            connection = null;
            Log.i(TAG, "USB readLoop exit unexpected=" + unexpected + " bytes=" + totalBytes
                    + " frames=" + frameCount.get() + " error=" + error);
            if (unexpected) {
                listener.onError(error != null ? error : "USB 接続が切断されました");
            }
        }
    }

    public void stop() {
        if (!running.get()) return;
        boolean viewerOffOk = sendViewerCommand("viewer off");
        Log.i(TAG, "USB viewer OFF notification=" + viewerOffOk);
        if (!running.getAndSet(false)) return;
        Thread t = thread;
        thread = null;
        if (t != null && t != Thread.currentThread()) {
            try {
                t.join(1200);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
            if (t.isAlive()) {
                UsbDeviceConnection c = connection;
                if (c != null) {
                    try {
                        c.close();
                    } catch (RuntimeException ignored) {
                    }
                }
                try {
                    t.join(300);
                } catch (InterruptedException ignored) {
                    Thread.currentThread().interrupt();
                }
            }
        }
    }
}
