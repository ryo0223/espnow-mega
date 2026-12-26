package com.espnow.livevideo;

import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.graphics.Paint;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.Bundle;
import android.util.Log;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.TextView;

import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;

/** Fullscreen USB host viewer for the ESP32-C6 ESP-NOW video receiver. */
public class MainActivity extends Activity {
    private static final String TAG = "EspNowVideo";

    private View root;
    private SurfaceView surfaceView;
    private SurfaceHolder surfaceHolder;
    private View osdContainer;
    private TextView osdText;
    private View waitingPanel;
    private TextView waitingTitle;
    private TextView waitingDetail;
    private Button waitingButton;

    private UsbManager usbManager;
    private String permissionAction;
    private BroadcastReceiver usbReceiver;
    private boolean receiverRegistered;
    private boolean permissionRequested;

    private volatile FrameDecoder decoder;
    private volatile boolean active;
    private UsbVideoReader reader;
    private UsbDevice currentDevice;
    private boolean hasVideo;
    private String lastOsd = "";
    private Paint bitmapPaint;

    private final AtomicBoolean renderScheduled = new AtomicBoolean(false);

    private final SurfaceHolder.Callback surfaceCallback = new SurfaceHolder.Callback() {
        @Override
        public void surfaceCreated(SurfaceHolder holder) {
            surfaceHolder = holder;
            applyFrameRate(holder);
        }

        @Override
        public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) {
            surfaceHolder = holder;
            applyFrameRate(holder);
            renderNow();
        }

        @Override
        public void surfaceDestroyed(SurfaceHolder holder) {
            if (surfaceHolder == holder) surfaceHolder = null;
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Log.i(TAG, "onCreate");
        setContentView(R.layout.activity_main);
        configureWindow();

        root = findViewById(R.id.root);
        surfaceView = findViewById(R.id.surface);
        osdContainer = findViewById(R.id.osd);
        osdText = findViewById(R.id.osd_text);
        waitingPanel = findViewById(R.id.waiting_panel);
        waitingTitle = findViewById(R.id.wait_title);
        waitingDetail = findViewById(R.id.wait_detail);
        waitingButton = findViewById(R.id.wait_button);

        bitmapPaint = new Paint(Paint.FILTER_BITMAP_FLAG | Paint.DITHER_FLAG);
        bitmapPaint.setFilterBitmap(true);

        surfaceView.getHolder().addCallback(surfaceCallback);
        surfaceView.setKeepScreenOn(true);
        root.setOnClickListener(v -> {
            if (!hasVideo || osdContainer == null) return;
            osdContainer.setVisibility(osdContainer.getVisibility() == View.VISIBLE
                    ? View.GONE : View.VISIBLE);
        });
        waitingButton.setOnClickListener(v -> {
            permissionRequested = false;
            disconnectUsb();
            connectOrRequestUsb();
        });

        usbManager = (UsbManager) getSystemService(Context.USB_SERVICE);
        permissionAction = getPackageName() + ".USB_PERMISSION";
        createUsbReceiver();
        registerUsbReceiver();
    }

    @Override
    protected void onStart() {
        super.onStart();
        active = true;
        Log.i(TAG, "onStart");
        if (decoder == null) {
            FrameDecoder d = new FrameDecoder(this::onDecoderFrameReady);
            decoder = d;
            d.start();
        }
        hasVideo = false;
        lastOsd = "";
        osdContainer.setVisibility(View.GONE);
        showWaiting("レシーバーを接続",
                "ESP32-C6 レシーバーを USB OTG ケーブルで接続してください。\n接続すると自動的に映像を表示します。",
                "再接続");
        connectOrRequestUsb();
    }

    @Override
    protected void onStop() {
        Log.i(TAG, "onStop");
        active = false;
        permissionRequested = false;
        disconnectUsb();
        FrameDecoder d = decoder;
        decoder = null;
        if (d != null) d.stop();
        super.onStop();
    }

    @Override
    protected void onDestroy() {
        if (receiverRegistered) {
            try {
                unregisterReceiver(usbReceiver);
            } catch (RuntimeException ignored) {
            }
            receiverRegistered = false;
        }
        FrameDecoder d = decoder;
        decoder = null;
        if (d != null) d.stop();
        super.onDestroy();
    }

    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) hideSystemBars();
    }

    private void configureWindow() {
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
        }
        if (Build.VERSION.SDK_INT >= 28) {
            WindowManager.LayoutParams lp = getWindow().getAttributes();
            lp.layoutInDisplayCutoutMode =
                    WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
            getWindow().setAttributes(lp);
        }
        hideSystemBars();
    }

    @SuppressWarnings("deprecation")
    private void hideSystemBars() {
        if (Build.VERSION.SDK_INT >= 30) {
            WindowInsetsController controller = getWindow().getInsetsController();
            if (controller != null) {
                controller.hide(WindowInsets.Type.systemBars());
                controller.setSystemBarsBehavior(
                        WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
            }
        } else {
            getWindow().getDecorView().setSystemUiVisibility(
                    View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                            | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                            | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
                            | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                            | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                            | View.SYSTEM_UI_FLAG_FULLSCREEN);
        }
    }

    /** Moto Edge 50 Pro has a 144 Hz pOLED; pin the surface hint to 60 Hz for 30 fps video. */
    private void applyFrameRate(SurfaceHolder holder) {
        if (Build.VERSION.SDK_INT < 30) return;
        Surface surface = holder.getSurface();
        if (surface == null || !surface.isValid()) return;
        try {
            surface.setFrameRate(60f, Surface.FRAME_RATE_COMPATIBILITY_FIXED_SOURCE);
        } catch (RuntimeException ignored) {
        }
    }

    private void createUsbReceiver() {
        usbReceiver = new BroadcastReceiver() {
            @Override
            public void onReceive(Context context, Intent intent) {
                if (intent == null) return;
                String action = intent.getAction();
                Log.i(TAG, "usb broadcast action=" + action);
                if (UsbManager.ACTION_USB_DEVICE_ATTACHED.equals(action)) {
                    permissionRequested = false;
                    if (active) connectOrRequestUsb();
                } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(action)) {
                    UsbDevice device = getDeviceExtra(intent);
                    if (currentDevice != null && device != null && sameDevice(device, currentDevice)) {
                        disconnectUsb();
                        if (active) {
                            showWaiting("レシーバーが切断されました",
                                    "USB OTG ケーブルを接続し直してください。",
                                    "再接続");
                        }
                    }
                } else if (permissionAction.equals(action)) {
                    permissionRequested = false;
                    UsbDevice device = getDeviceExtra(intent);
                    boolean granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false);
                    if (!active) return;
                    if (device != null && granted) {
                        connectOrRequestUsb();
                    } else {
                        showWaiting("USB アクセスが拒否されました",
                                "C6 レシーバー（303A:1001）へのアクセスを許可してください。",
                                "許可を求める");
                    }
                }
            }
        };
    }

    private void registerUsbReceiver() {
        IntentFilter filter = new IntentFilter();
        filter.addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED);
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        filter.addAction(permissionAction);
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_EXPORTED);
        } else {
            registerReceiver(usbReceiver, filter);
        }
        receiverRegistered = true;
    }

    @SuppressWarnings("deprecation")
    private UsbDevice getDeviceExtra(Intent intent) {
        if (Build.VERSION.SDK_INT >= 33) {
            return intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice.class);
        }
        return intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
    }

    private UsbDevice findReceiverDevice() {
        for (UsbDevice device : usbManager.getDeviceList().values()) {
            if (device.getVendorId() == VideoProtocol.USB_VENDOR_ESPRESSIF
                    && device.getProductId() == VideoProtocol.USB_PRODUCT_VIDEO) {
                return device;
            }
        }
        return null;
    }

    private static boolean sameDevice(UsbDevice a, UsbDevice b) {
        return a != null && b != null && a.getDeviceName().equals(b.getDeviceName());
    }

    private void requestUsbPermission(UsbDevice device) {
        Intent intent = new Intent(permissionAction).setPackage(getPackageName());
        int flags = PendingIntent.FLAG_UPDATE_CURRENT;
        if (Build.VERSION.SDK_INT >= 31) {
            flags |= PendingIntent.FLAG_MUTABLE;
        }
        PendingIntent pi = PendingIntent.getBroadcast(this, 0, intent, flags);
        usbManager.requestPermission(device, pi);
    }

    private void connectOrRequestUsb() {
        if (!active) return;
        UsbDevice found = findReceiverDevice();
        Log.i(TAG, "connectOrRequestUsb found=" + (found == null ? "none" : found.getDeviceName())
                + " permission=" + (found != null && usbManager.hasPermission(found))
                + " readerRunning=" + (reader != null && reader.isRunning()));
        if (found == null) {
            if (reader != null && reader.isRunning()) return;
            showWaiting("レシーバーを接続",
                    "ESP32-C6 レシーバーを USB OTG ケーブルで接続してください。\n接続すると自動的に映像を表示します。",
                    "再接続");
            return;
        }
        if (!usbManager.hasPermission(found)) {
            showWaiting("USB アクセスを許可",
                    "C6 レシーバー（303A:1001）へのアクセスを許可してください。\n許可ダイアログが出ない場合は「許可を求める」を押してください。",
                    "許可を求める");
            if (!permissionRequested) {
                permissionRequested = true;
                requestUsbPermission(found);
            }
            return;
        }
        if (reader != null && reader.isRunning() && sameDevice(reader.getDevice(), found)) {
            return;
        }
        disconnectUsb();
        startReceiver(found);
    }

    private void startReceiver(UsbDevice device) {
        FrameDecoder currentDecoder = decoder;
        if (currentDecoder == null) return;
        currentDecoder.resetLatency();
        UsbVideoReader r = new UsbVideoReader(usbManager, device, new UsbVideoReader.Listener() {
            @Override
            public void onFrame(VideoProtocol.Frame frame) {
                FrameDecoder d = decoder;
                if (d != null) d.submit(frame);
            }

            @Override
            public void onError(String message) {
                runOnUiThread(() -> handleReaderError(message));
            }
        });
        if (!r.start()) {
            String err = r.getLastError();
            Log.e(TAG, "reader start failed: " + err);
            r.stop();
            showWaiting("USB 接続エラー",
                    (err == null || err.isEmpty() ? "USB 受信を開始できませんでした" : err)
                            + "\nケーブルまたはポートを変えて再接続してください。",
                    "再接続");
            return;
        }
        Log.i(TAG, "reader started OK");
        reader = r;
        currentDevice = device;
        hasVideo = false;
        osdContainer.setVisibility(View.GONE);
        showWaiting("映像を待っています",
                "C6 レシーバーに接続済み。\n映像ストリームを待機しています。",
                "再接続");
    }

    private void handleReaderError(String message) {
        if (!active) return;
        Log.e(TAG, "reader error: " + message);
        disconnectUsb();
        showWaiting("USB 接続が切れました",
                (message == null || message.isEmpty() ? "USB 受信が停止しました" : message)
                        + "\nケーブルを確認して再接続してください。",
                "再接続");
    }

    private void disconnectUsb() {
        Log.i(TAG, "disconnectUsb");
        UsbVideoReader r = reader;
        reader = null;
        currentDevice = null;
        if (r != null) r.stop();
        hasVideo = false;
        if (osdContainer != null) osdContainer.setVisibility(View.GONE);
    }

    private void showWaiting(String title, String detail, String buttonLabel) {
        runOnUiThread(() -> {
            if (waitingPanel == null) return;
            waitingTitle.setText(title);
            waitingDetail.setText(detail);
            waitingButton.setText(buttonLabel);
            waitingPanel.setVisibility(View.VISIBLE);
            waitingPanel.bringToFront();
            if (osdContainer != null) osdContainer.setVisibility(View.GONE);
        });
    }

    private void onDecoderFrameReady() {
        if (!active) return;
        if (!renderScheduled.compareAndSet(false, true)) return;
        runOnUiThread(() -> {
            renderScheduled.set(false);
            if (!active) return;
            FrameDecoder d = decoder;
            if (d == null) return;
            if (!hasVideo) {
                hasVideo = true;
                Log.i(TAG, "first decoded frame received -> showing video");
                waitingPanel.setVisibility(View.GONE);
                osdContainer.setVisibility(View.VISIBLE);
            }
            SurfaceHolder holder = surfaceHolder;
            if (holder != null) {
                d.renderFrame(holder, surfaceView.getWidth(), surfaceView.getHeight(), bitmapPaint);
            }
            updateOsd(d);
        });
    }

    private void renderNow() {
        if (!active || !hasVideo) return;
        FrameDecoder d = decoder;
        SurfaceHolder holder = surfaceHolder;
        if (d == null || holder == null) return;
        d.renderFrame(holder, surfaceView.getWidth(), surfaceView.getHeight(), bitmapPaint);
        updateOsd(d);
    }

    private void updateOsd(FrameDecoder decoder) {
        FrameDecoder.Stats s = decoder.snapshot();
        float fps = s.displayFpsX10 / 10.0f;
        String lat = s.latencyValid
                ? String.format(Locale.US, "+%d ms", s.latencyMs)
                : "--";
        String text = String.format(Locale.US,
                "RSSI %d dBm  CH %d  FPS %.1f\nFEC %d  REASM %d ms  LAT %s  DROP %d",
                s.rssi, s.channel, fps, s.fecRecovered, s.reasmMs, lat, s.droppedFrames);
        if (!text.equals(lastOsd)) {
            lastOsd = text;
            osdText.setText(text);
        }
    }
}
