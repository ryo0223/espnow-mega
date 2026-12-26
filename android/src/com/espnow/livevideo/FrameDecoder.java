package com.espnow.livevideo;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;
import android.os.Process;
import android.os.SystemClock;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.util.Log;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.Condition;
import java.util.concurrent.locks.ReentrantLock;
import java.util.concurrent.TimeUnit;

/** Decodes only the newest JPEG frame on a worker thread and double-buffers bitmaps. */
public final class FrameDecoder {
    private static final String TAG = "EspNowVideo";

    public interface Listener {
        void onFrameReady();
    }

    public static final class Stats {
        public final int rssi;
        public final int channel;
        public final int fpsX10;
        public final int displayFpsX10;
        public final int fecRecovered;
        public final int reasmMs;
        public final long frameId;
        public final boolean latencyValid;
        public final long latencyMs;
        public final int droppedFrames;
        public final int decodedFrames;

        Stats(int rssi, int channel, int fpsX10, int displayFpsX10, int fecRecovered, int reasmMs,
              long frameId, boolean latencyValid, long latencyMs,
              int droppedFrames, int decodedFrames) {
            this.rssi = rssi;
            this.channel = channel;
            this.fpsX10 = fpsX10;
            this.displayFpsX10 = displayFpsX10;
            this.fecRecovered = fecRecovered;
            this.reasmMs = reasmMs;
            this.frameId = frameId;
            this.latencyValid = latencyValid;
            this.latencyMs = latencyMs;
            this.droppedFrames = droppedFrames;
            this.decodedFrames = decodedFrames;
        }
    }

    private final Listener listener;
    private final AtomicBoolean running = new AtomicBoolean(false);
    private final ReentrantLock queueLock = new ReentrantLock();
    private final Condition queueCond = queueLock.newCondition();
    private VideoProtocol.Frame pending;
    private Thread thread;

    private final Object lock = new Object();
    private Bitmap displayBitmap;
    private Bitmap spareBitmap;
    private int mRssi;
    private int mChannel;
    private int mFpsX10;
    private int mDisplayFpsX10;
    private int mFpsWindowFrames;
    private long mFpsWindowStartMs;
    private int mFecRecovered;
    private int mReasmMs;
    private long mFrameId;
    private boolean mLatencyValid;
    private long mLatencyMs;
    private long mMinRawDeltaMs = Long.MAX_VALUE;

    private final AtomicInteger droppedFrames = new AtomicInteger();
    private final AtomicInteger decodedFrames = new AtomicInteger();

    public FrameDecoder(Listener listener) {
        this.listener = listener;
    }

    public void start() {
        if (!running.compareAndSet(false, true)) return;
        thread = new Thread(this::decodeLoop, "frame-decode");
        thread.start();
    }

    public void stop() {
        if (!running.getAndSet(false)) return;
        queueLock.lock();
        try {
            pending = null;
            queueCond.signalAll();
        } finally {
            queueLock.unlock();
        }
        Thread t = thread;
        thread = null;
        if (t != null && t != Thread.currentThread()) {
            try {
                t.join(1500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
        synchronized (lock) {
            if (displayBitmap != null) {
                displayBitmap.recycle();
                displayBitmap = null;
            }
            if (spareBitmap != null) {
                spareBitmap.recycle();
                spareBitmap = null;
            }
            mLatencyValid = false;
            mLatencyMs = 0;
            mMinRawDeltaMs = Long.MAX_VALUE;
        }
        droppedFrames.set(0);
        decodedFrames.set(0);
    }

    public void resetLatency() {
        synchronized (lock) {
            mMinRawDeltaMs = Long.MAX_VALUE;
            mLatencyValid = false;
            mLatencyMs = 0;
        }
    }

    public void submit(VideoProtocol.Frame frame) {
        if (!running.get()) return;
        queueLock.lock();
        try {
            if (pending != null) {
                droppedFrames.incrementAndGet();
            }
            pending = frame;
            queueCond.signal();
        } finally {
            queueLock.unlock();
        }
    }

    public Stats snapshot() {
        synchronized (lock) {
            return new Stats(mRssi, mChannel, mFpsX10, mDisplayFpsX10, mFecRecovered, mReasmMs,
                    mFrameId, mLatencyValid, mLatencyMs,
                    droppedFrames.get(), decodedFrames.get());
        }
    }

    private void decodeLoop() {
        Process.setThreadPriority(Process.THREAD_PRIORITY_DISPLAY);
        while (running.get()) {
            VideoProtocol.Frame frame;
            queueLock.lock();
            try {
                while (running.get() && pending == null) {
                    try {
                        queueCond.await(250, TimeUnit.MILLISECONDS);
                    } catch (InterruptedException e) {
                        if (!running.get()) return;
                    }
                }
                if (!running.get()) return;
                frame = pending;
                pending = null;
            } finally {
                queueLock.unlock();
            }
            if (frame == null) continue;

            Bitmap decoded = decodeJpeg(frame.jpeg);
            if (decoded == null) {
                droppedFrames.incrementAndGet();
                if (droppedFrames.get() <= 3 || (droppedFrames.get() % 60) == 0) {
                    Log.w(TAG, "JPEG decode failed frame_id=" + frame.frameId
                            + " bytes=" + frame.frameLen + " dropped=" + droppedFrames.get());
                }
                continue;
            }
            if (decodedFrames.get() == 0) {
                Log.i(TAG, "JPEG first decode OK " + decoded.getWidth() + "x" + decoded.getHeight());
            }

            long hostMs = SystemClock.elapsedRealtime();
            synchronized (lock) {
                if (mFpsWindowStartMs == 0L) {
                    mFpsWindowStartMs = hostMs;
                    mFpsWindowFrames = 0;
                }
                mFpsWindowFrames++;
                long windowMs = hostMs - mFpsWindowStartMs;
                if (windowMs >= 1000L) {
                    mDisplayFpsX10 = (int) ((mFpsWindowFrames * 10000L) / windowMs);
                    mFpsWindowFrames = 0;
                    mFpsWindowStartMs = hostMs;
                }
                long rawDelta = hostMs - (frame.txTsMs & 0xFFFFFFFFL);
                if (mMinRawDeltaMs == Long.MAX_VALUE || rawDelta < mMinRawDeltaMs) {
                    mMinRawDeltaMs = rawDelta;
                }
                long rel = rawDelta - mMinRawDeltaMs;
                if (rel < 0) rel = 0;

                Bitmap old = displayBitmap;
                displayBitmap = decoded;
                mRssi = frame.rssi;
                mChannel = frame.channel;
                mFpsX10 = frame.fpsX10;
                mFecRecovered = frame.fecRecovered;
                mReasmMs = frame.rxReasmMs;
                mFrameId = frame.frameId;
                mLatencyValid = frame.txTsMs != 0L;
                mLatencyMs = rel;
                if (spareBitmap != null && spareBitmap != old) {
                    spareBitmap.recycle();
                }
                spareBitmap = old;
            }
            decodedFrames.incrementAndGet();
            listener.onFrameReady();
        }
    }

    private Bitmap decodeJpeg(byte[] jpeg) {
        BitmapFactory.Options bounds = new BitmapFactory.Options();
        bounds.inJustDecodeBounds = true;
        BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, bounds);
        int width = bounds.outWidth;
        int height = bounds.outHeight;
        if (width <= 0 || height <= 0) return null;

        Bitmap target;
        synchronized (lock) {
            target = spareBitmap;
            spareBitmap = null;
        }

        boolean canReuse = target != null && !target.isRecycled() && target.isMutable()
                && target.getConfig() == Bitmap.Config.ARGB_8888
                && target.getWidth() == width && target.getHeight() == height;

        BitmapFactory.Options opt = new BitmapFactory.Options();
        opt.inPreferredConfig = Bitmap.Config.ARGB_8888;
        opt.inMutable = true;
        opt.inScaled = false;
        if (canReuse) {
            opt.inBitmap = target;
        }

        Bitmap decoded = null;
        try {
            decoded = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, opt);
        } catch (IllegalArgumentException | OutOfMemoryError ignored) {
            decoded = null;
        }
        if (decoded == null && canReuse) {
            opt.inBitmap = null;
            try {
                decoded = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, opt);
            } catch (IllegalArgumentException | OutOfMemoryError ignored) {
                decoded = null;
            }
        }

        if (decoded == null) {
            if (target != null && !target.isRecycled()) {
                synchronized (lock) {
                    if (spareBitmap == null) {
                        spareBitmap = target;
                    } else {
                        target.recycle();
                    }
                }
            }
            return null;
        }
        if (target != null && decoded != target && !target.isRecycled()) {
            target.recycle();
        }
        return decoded;
    }

    /** Draws the newest bitmap into a SurfaceHolder. Call from the UI thread. */
    public boolean renderFrame(SurfaceHolder holder, int viewW, int viewH, Paint paint) {
        synchronized (lock) {
            Bitmap bitmap = displayBitmap;
            if (bitmap == null || bitmap.isRecycled() || viewW <= 0 || viewH <= 0) return false;
            Surface surface = holder.getSurface();
            if (surface == null || !surface.isValid()) return false;

            Canvas canvas = null;
            try {
                try {
                    canvas = holder.lockHardwareCanvas();
                } catch (RuntimeException ignored) {
                    canvas = null;
                }
                if (canvas == null) {
                    try {
                        canvas = holder.lockCanvas();
                    } catch (RuntimeException ignored) {
                        canvas = null;
                    }
                }
                if (canvas == null) return false;

                canvas.drawColor(Color.BLACK);
                float bw = bitmap.getWidth();
                float bh = bitmap.getHeight();
                // Keep a fixed 16:9 viewport so FHD/HD/VGA tier transitions don't resize the picture.
                final float targetAspect = 16.0f / 9.0f;
                int dw;
                int dh;
                if ((float) viewW / (float) viewH > targetAspect) {
                    dh = viewH;
                    dw = Math.max(1, Math.round(dh * targetAspect));
                } else {
                    dw = viewW;
                    dh = Math.max(1, Math.round(dw / targetAspect));
                }
                int left = (viewW - dw) / 2;
                int top = (viewH - dh) / 2;
                Rect src = null;
                float srcAspect = bw / bh;
                if (Math.abs(srcAspect - targetAspect) > 0.01f) {
                    if (srcAspect > targetAspect) {
                        int sw = Math.max(1, Math.round(bh * targetAspect));
                        int sx = Math.max(0, (Math.round(bw) - sw) / 2);
                        src = new Rect(sx, 0, Math.min(Math.round(bw), sx + sw), Math.round(bh));
                    } else {
                        int sh = Math.max(1, Math.round(bw / targetAspect));
                        int sy = Math.max(0, (Math.round(bh) - sh) / 2);
                        src = new Rect(0, sy, Math.round(bw), Math.min(Math.round(bh), sy + sh));
                    }
                }
                Rect dst = new Rect(left, top, left + dw, top + dh);
                canvas.drawBitmap(bitmap, src, dst, paint);
                return true;
            } finally {
                if (canvas != null) {
                    try {
                        holder.unlockCanvasAndPost(canvas);
                    } catch (RuntimeException ignored) {
                    }
                }
            }
        }
    }
}
