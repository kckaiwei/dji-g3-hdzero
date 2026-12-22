package com.glassline.g2gcapture;

import android.Manifest;
import android.app.Activity;
import android.content.ContentResolver;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.database.Cursor;
import android.graphics.Color;
import android.graphics.Typeface;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraConstrainedHighSpeedCaptureSession;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.OutputConfiguration;
import android.hardware.camera2.params.SessionConfiguration;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.MediaRecorder;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.ParcelFileDescriptor;
import android.provider.MediaStore;
import android.util.Log;
import android.util.Range;
import android.util.Size;
import android.view.Gravity;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.File;
import java.io.FileOutputStream;
import java.lang.ref.WeakReference;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.Executor;

public class CaptureActivity extends Activity {
    private static final String TAG = "G2GCapture";
    private static final int REQ_CAMERA_PERMISSION = 1001;
    private static final String DEFAULT_SUBDIR = "g2g_capture";
    private static volatile WeakReference<CaptureActivity> activeInstanceRef = new WeakReference<>(null);

    private SurfaceView surfaceView;
    private TextView hudText;
    private Button focusButton;
    private Button recordButton;

    private HandlerThread bgThread;
    private Handler bgHandler;

    private CameraManager cameraManager;
    private CameraDevice cameraDevice;
    private CameraConstrainedHighSpeedCaptureSession hsSession;
    private CameraCaptureSession previewSession;
    private MediaRecorder mediaRecorder;
    private ParcelFileDescriptor mediaStorePfd;
    private Uri mediaStoreUri;
    private String currentOutputPath = "";
    private String currentRelativeSubdir = DEFAULT_SUBDIR;

    private String selectedCameraId;
    private CameraCharacteristics selectedChars;
    private Size selectedSize = new Size(1920, 1080);
    private int selectedFps = 240;
    private Range<Integer> recordFpsRange = new Range<>(240, 240);
    private Range<Integer> previewFpsRange = new Range<>(30, 240);

    private boolean autoRecord = false;
    private boolean focusLockOnly = false;
    private boolean finishAfter = false;
    private int requestedDurationMs = 4000;
    private int requestedFocusTimeoutMs = 3000;
    private int requestedFps = 240;
    private int requestedWidth = 1920;
    private int requestedHeight = 1080;
    private int requestedExposureUs = 1000;
    private int requestedIso = 800;
    private float requestedFocusMeters = 0.40f;
    private int requestedBitrate = 35000000;
    private String requestedOutputName = "";
    private String requestedCameraId = "";

    private volatile boolean surfaceReady = false;
    private volatile boolean isRecording = false;
    private volatile boolean stopInProgress = false;
    private volatile boolean afLockInProgress = false;
    private volatile boolean afLockedOk = false;
    private volatile int lastAfState = -1;
    private volatile float lockedFocusDiopters = -1.0f;
    private volatile long recordStartWallMs = 0L;
    private volatile long firstSensorTimestampNs = 0L;
    private volatile long lastSensorTimestampNs = 0L;
    private volatile long recordedSensorFrames = 0L;
    private volatile long lastActualExposureNs = 0L;
    private volatile int lastActualIso = 0;
    private volatile float lastActualFocusDiopters = 0.0f;

    private Runnable stopRunnable;
    private Runnable focusTimeoutRunnable;

    public static CaptureActivity getActiveInstance() {
        return activeInstanceRef.get();
    }

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        activeInstanceRef = new WeakReference<>(this);

        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (Build.VERSION.SDK_INT >= 27) {
            setShowWhenLocked(true);
            setTurnScreenOn(true);
        }

        buildUi();
        parseIntentExtras(getIntent());

        cameraManager = (CameraManager) getSystemService(Context.CAMERA_SERVICE);
        startBackgroundThread();

        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA_PERMISSION);
        } else {
            prepareCameraConfiguration();
        }
    }

    @Override
    protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent);
        setIntent(intent);
        parseIntentExtras(intent);
        if (bgHandler == null) {
            return;
        }
        if (focusLockOnly && !isRecording) {
            bgHandler.post(new Runnable() {
                @Override
                public void run() {
                    if (cameraDevice != null && surfaceReady) {
                        startFocusLockSession();
                    } else {
                        prepareCameraConfiguration();
                    }
                }
            });
        } else if (autoRecord && !isRecording) {
            bgHandler.post(new Runnable() {
                @Override
                public void run() {
                    if (cameraDevice != null && surfaceReady) {
                        startRecordingSession();
                    } else {
                        prepareCameraConfiguration();
                    }
                }
            });
        }
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQ_CAMERA_PERMISSION) {
            if (grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                prepareCameraConfiguration();
            } else {
                writeStatusJson("error", "CAMERA permission denied");
                updateHud("ERROR: CAMERA permission denied");
                if (finishAfter) {
                    finish();
                }
            }
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        if (activeInstanceRef.get() == this) {
            activeInstanceRef = new WeakReference<>(null);
        }
        closeCameraAndRecorderSync();
        stopBackgroundThread();
    }

    public void requestStopFromExternal() {
        if (bgHandler != null) {
            bgHandler.post(new Runnable() {
                @Override
                public void run() {
                    stopRecordingAndFinalize();
                }
            });
        }
    }

    private void buildUi() {
        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(Color.BLACK);

        surfaceView = new SurfaceView(this);
        FrameLayout.LayoutParams svParams = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT,
                FrameLayout.LayoutParams.MATCH_PARENT);
        root.addView(surfaceView, svParams);

        View divider = new View(this);
        divider.setBackgroundColor(Color.argb(120, 0, 255, 255));
        FrameLayout.LayoutParams divParams = new FrameLayout.LayoutParams(
                2,
                FrameLayout.LayoutParams.MATCH_PARENT,
                Gravity.CENTER_HORIZONTAL);
        root.addView(divider, divParams);

        hudText = new TextView(this);
        hudText.setTextColor(Color.WHITE);
        hudText.setBackgroundColor(Color.argb(160, 0, 0, 0));
        hudText.setTypeface(Typeface.MONOSPACE);
        hudText.setTextSize(13f);
        hudText.setPadding(16, 10, 16, 10);
        hudText.setText("Initializing Pixel8 G2G Capture...");
        FrameLayout.LayoutParams hudParams = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT,
                FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.TOP | Gravity.START);
        hudParams.setMargins(16, 16, 16, 16);
        root.addView(hudText, hudParams);

        LinearLayout controls = new LinearLayout(this);
        controls.setOrientation(LinearLayout.HORIZONTAL);
        focusButton = new Button(this);
        focusButton.setText("FOCUS");
        focusButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                if (bgHandler == null) {
                    return;
                }
                bgHandler.post(new Runnable() {
                    @Override
                    public void run() {
                        if (!isRecording && !afLockInProgress) {
                            focusLockOnly = true;
                            autoRecord = false;
                            finishAfter = false;
                            startFocusLockSession();
                        }
                    }
                });
            }
        });
        controls.addView(focusButton);

        recordButton = new Button(this);
        recordButton.setText("REC");
        recordButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                if (bgHandler == null) {
                    return;
                }
                bgHandler.post(new Runnable() {
                    @Override
                    public void run() {
                        if (isRecording) {
                            stopRecordingAndFinalize();
                        } else {
                            autoRecord = false;
                            finishAfter = false;
                            startRecordingSession();
                        }
                    }
                });
            }
        });
        controls.addView(recordButton);

        FrameLayout.LayoutParams ctrlParams = new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.WRAP_CONTENT,
                FrameLayout.LayoutParams.WRAP_CONTENT,
                Gravity.BOTTOM | Gravity.END);
        ctrlParams.setMargins(20, 20, 20, 20);
        root.addView(controls, ctrlParams);

        setContentView(root);

        surfaceView.getHolder().addCallback(new SurfaceHolder.Callback() {
            @Override
            public void surfaceCreated(SurfaceHolder holder) {
                surfaceReady = true;
                if (cameraDevice != null && bgHandler != null) {
                    bgHandler.post(new Runnable() {
                        @Override
                        public void run() {
                            if (focusLockOnly && !isRecording) {
                                startFocusLockSession();
                            } else if (autoRecord && !isRecording) {
                                startRecordingSession();
                            } else if (!isRecording) {
                                startPreviewOnlySession();
                            }
                        }
                    });
                }
            }

            @Override
            public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) {
                surfaceReady = true;
            }

            @Override
            public void surfaceDestroyed(SurfaceHolder holder) {
                surfaceReady = false;
            }
        });
    }

    private void parseIntentExtras(Intent intent) {
        if (intent == null) {
            return;
        }
        String action = intent.getAction();
        boolean isCaptureAction = CaptureBroadcastReceiver.ACTION_CAPTURE.equals(action);
        boolean isFocusAction = CaptureBroadcastReceiver.ACTION_FOCUS_LOCK.equals(action);
        focusLockOnly = intent.getBooleanExtra("focus_lock_only", isFocusAction);
        autoRecord = !focusLockOnly && intent.getBooleanExtra("auto_record", isCaptureAction);
        finishAfter = intent.getBooleanExtra("finish_after", autoRecord && !focusLockOnly);

        int durSec = intent.getIntExtra("duration_sec", 4);
        int durMs = intent.getIntExtra("duration_ms", durSec * 1000);
        if (durMs < 500) {
            durMs = 500;
        } else if (durMs > 60000) {
            durMs = 60000;
        }
        requestedDurationMs = durMs;

        int focTimeout = intent.getIntExtra("focus_timeout_ms", 3000);
        if (focTimeout < 800) {
            focTimeout = 800;
        } else if (focTimeout > 10000) {
            focTimeout = 10000;
        }
        requestedFocusTimeoutMs = focTimeout;

        if (intent.getBooleanExtra("reset_focus_lock", false)) {
            lockedFocusDiopters = -1.0f;
            afLockedOk = false;
        }
        if (intent.hasExtra("locked_focus_diopters")) {
            float explicitDiop = intent.getFloatExtra("locked_focus_diopters", -1.0f);
            if (explicitDiop >= 0.0f) {
                lockedFocusDiopters = explicitDiop;
                afLockedOk = true;
            }
        }

        requestedFps = intent.getIntExtra("fps", 240);
        requestedWidth = intent.getIntExtra("width", 1920);
        requestedHeight = intent.getIntExtra("height", 1080);
        requestedExposureUs = intent.getIntExtra("exposure_us", 1000);
        requestedIso = intent.getIntExtra("iso", 800);
        requestedFocusMeters = intent.getFloatExtra("focus_m", 0.40f);
        requestedBitrate = intent.getIntExtra("bitrate", 35000000);

        String outName = intent.getStringExtra("output_name");
        requestedOutputName = outName != null ? outName.trim() : "";

        String outSubdir = intent.getStringExtra("output_subdir");
        if (outSubdir != null && !outSubdir.trim().isEmpty()) {
            currentRelativeSubdir = outSubdir.trim();
        } else {
            currentRelativeSubdir = DEFAULT_SUBDIR;
        }

        String camId = intent.getStringExtra("camera_id");
        requestedCameraId = camId != null ? camId.trim() : "";
    }

    private void startBackgroundThread() {
        bgThread = new HandlerThread("G2GCaptureBg");
        bgThread.start();
        bgHandler = new Handler(bgThread.getLooper());
    }

    private void stopBackgroundThread() {
        if (bgThread != null) {
            bgThread.quitSafely();
            try {
                bgThread.join(1500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
            bgThread = null;
            bgHandler = null;
        }
    }

    private void prepareCameraConfiguration() {
        try {
            if (!selectHighSpeedCameraAndProfile()) {
                writeStatusJson("error", "No high-speed back camera configuration found");
                updateHud("ERROR: No high-speed camera config");
                if (finishAfter) {
                    finish();
                }
                return;
            }
            runOnUiThread(new Runnable() {
                @Override
                public void run() {
                    surfaceView.getHolder().setFixedSize(selectedSize.getWidth(), selectedSize.getHeight());
                    updateHud(String.format(
                            Locale.US,
                            "CAM %s | %dx%d @ %dfps | exp=%dus ISO=%d focus=%.2fm",
                            selectedCameraId,
                            selectedSize.getWidth(),
                            selectedSize.getHeight(),
                            selectedFps,
                            requestedExposureUs,
                            requestedIso,
                            requestedFocusMeters));
                }
            });
            openCamera();
        } catch (Exception exc) {
            Log.e(TAG, "prepareCameraConfiguration failed", exc);
            writeStatusJson("error", "Camera init failed: " + exc.getMessage());
            if (finishAfter) {
                finish();
            }
        }
    }

    private boolean selectHighSpeedCameraAndProfile() throws Exception {
        String[] ids = cameraManager.getCameraIdList();
        String chosenId = null;
        CameraCharacteristics chosenChars = null;
        Size chosenSize = null;
        int chosenFps = 0;
        Range<Integer> chosenRecordRange = null;
        Range<Integer> chosenPreviewRange = null;

        int[] fpsCandidates = requestedFps >= 240 ? new int[]{240, 120} : new int[]{requestedFps, 120, 240};
        Size[] sizeCandidates = new Size[]{
                new Size(requestedWidth, requestedHeight),
                new Size(1920, 1080),
                new Size(1280, 720)
        };

        for (String id : ids) {
            if (!requestedCameraId.isEmpty() && !requestedCameraId.equals(id)) {
                continue;
            }
            CameraCharacteristics cc = cameraManager.getCameraCharacteristics(id);
            Integer facing = cc.get(CameraCharacteristics.LENS_FACING);
            if (requestedCameraId.isEmpty() && (facing == null || facing != CameraCharacteristics.LENS_FACING_BACK)) {
                continue;
            }
            if (!hasHighSpeedCapability(cc)) {
                continue;
            }
            StreamConfigurationMap map = cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            if (map == null) {
                continue;
            }
            Size[] hsSizes = map.getHighSpeedVideoSizes();
            if (hsSizes == null || hsSizes.length == 0) {
                continue;
            }

            for (int targetFps : fpsCandidates) {
                for (Size candSize : sizeCandidates) {
                    if (!containsSize(hsSizes, candSize)) {
                        continue;
                    }
                    Range<Integer>[] ranges = map.getHighSpeedVideoFpsRangesFor(candSize);
                    if (ranges == null) {
                        continue;
                    }
                    Range<Integer> fixedRange = findRange(ranges, targetFps, targetFps);
                    Range<Integer> varRange = findPreviewRange(ranges, targetFps);
                    if (fixedRange != null) {
                        chosenId = id;
                        chosenChars = cc;
                        chosenSize = candSize;
                        chosenFps = targetFps;
                        chosenRecordRange = fixedRange;
                        chosenPreviewRange = varRange != null ? varRange : fixedRange;
                        break;
                    }
                }
                if (chosenId != null) {
                    break;
                }
            }
            if (chosenId != null) {
                break;
            }
        }

        if (chosenId == null) {
            return false;
        }
        selectedCameraId = chosenId;
        selectedChars = chosenChars;
        selectedSize = chosenSize;
        selectedFps = chosenFps;
        recordFpsRange = chosenRecordRange;
        previewFpsRange = chosenPreviewRange;
        Log.i(TAG, "Selected camera=" + selectedCameraId + " size=" + selectedSize + " fps=" + selectedFps
                + " recordRange=" + recordFpsRange + " previewRange=" + previewFpsRange);
        return true;
    }

    private boolean hasHighSpeedCapability(CameraCharacteristics cc) {
        int[] caps = cc.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
        if (caps == null) {
            return false;
        }
        for (int cap : caps) {
            if (cap == CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_CONSTRAINED_HIGH_SPEED_VIDEO) {
                return true;
            }
        }
        return false;
    }

    private boolean containsSize(Size[] sizes, Size target) {
        for (Size s : sizes) {
            if (s.getWidth() == target.getWidth() && s.getHeight() == target.getHeight()) {
                return true;
            }
        }
        return false;
    }

    private Range<Integer> findRange(Range<Integer>[] ranges, int lower, int upper) {
        for (Range<Integer> r : ranges) {
            if (r.getLower() == lower && r.getUpper() == upper) {
                return r;
            }
        }
        return null;
    }

    private Range<Integer> findPreviewRange(Range<Integer>[] ranges, int upper) {
        Range<Integer> best = null;
        for (Range<Integer> r : ranges) {
            if (r.getUpper() == upper && r.getLower() <= 30) {
                best = r;
                break;
            }
        }
        return best;
    }

    private void openCamera() {
        if (cameraDevice != null) {
            return;
        }
        try {
            cameraManager.openCamera(selectedCameraId, new CameraDevice.StateCallback() {
                @Override
                public void onOpened(CameraDevice camera) {
                    cameraDevice = camera;
                    if (surfaceReady) {
                        if (focusLockOnly) {
                            startFocusLockSession();
                        } else if (autoRecord) {
                            startRecordingSession();
                        } else {
                            startPreviewOnlySession();
                        }
                    }
                }

                @Override
                public void onDisconnected(CameraDevice camera) {
                    camera.close();
                    cameraDevice = null;
                }

                @Override
                public void onError(CameraDevice camera, int error) {
                    camera.close();
                    cameraDevice = null;
                    writeStatusJson("error", "CameraDevice error code " + error);
                    if (finishAfter) {
                        finish();
                    }
                }
            }, bgHandler);
        } catch (Exception exc) {
            Log.e(TAG, "openCamera failed", exc);
            writeStatusJson("error", "openCamera failed: " + exc.getMessage());
            if (finishAfter) {
                finish();
            }
        }
    }

    private Executor getBgExecutor() {
        return new Executor() {
            @Override
            public void execute(Runnable command) {
                if (bgHandler != null) {
                    bgHandler.post(command);
                }
            }
        };
    }

    private void closeActiveSessions() {
        afLockInProgress = false;
        if (focusTimeoutRunnable != null && bgHandler != null) {
            bgHandler.removeCallbacks(focusTimeoutRunnable);
            focusTimeoutRunnable = null;
        }
        if (hsSession != null) {
            try {
                hsSession.stopRepeating();
            } catch (Exception ignored) {
            }
            try {
                hsSession.close();
            } catch (Exception ignored) {
            }
            hsSession = null;
        }
        if (previewSession != null) {
            try {
                previewSession.stopRepeating();
            } catch (Exception ignored) {
            }
            try {
                previewSession.close();
            } catch (Exception ignored) {
            }
            previewSession = null;
        }
    }

    private void startFocusLockSession() {
        if (cameraDevice == null || !surfaceReady || isRecording) {
            return;
        }
        closeActiveSessions();
        afLockInProgress = true;
        afLockedOk = false;
        lastAfState = -1;
        lastActualFocusDiopters = -1.0f;
        writeStatusJson("focusing", "Focusing on single LED target");
        updateHud("FOCUSING ON 1 LED...");

        try {
            final Surface previewSurface = surfaceView.getHolder().getSurface();
            List<OutputConfiguration> outputs = new ArrayList<>();
            outputs.add(new OutputConfiguration(previewSurface));
            SessionConfiguration cfg = new SessionConfiguration(
                    SessionConfiguration.SESSION_REGULAR,
                    outputs,
                    getBgExecutor(),
                    new CameraCaptureSession.StateCallback() {
                        @Override
                        public void onConfigured(CameraCaptureSession session) {
                            if (cameraDevice == null || !afLockInProgress) {
                                return;
                            }
                            previewSession = session;
                            try {
                                final CaptureRequest.Builder pb = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                pb.addTarget(previewSurface);
                                pb.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                                pb.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                                pb.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_AUTO);
                                pb.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_IDLE);
                                pb.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                                        CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
                                pb.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                                        CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);

                                final boolean[] triggered = new boolean[]{false};
                                final long[] triggerMs = new long[]{0L};

                                final CameraCaptureSession.CaptureCallback afCb = new CameraCaptureSession.CaptureCallback() {
                                    @Override
                                    public void onCaptureCompleted(
                                            CameraCaptureSession s,
                                            CaptureRequest request,
                                            TotalCaptureResult result) {
                                        if (!afLockInProgress) {
                                            return;
                                        }
                                        Float fd = result.get(CaptureResult.LENS_FOCUS_DISTANCE);
                                        if (fd != null && !Float.isNaN(fd) && fd >= 0.0f) {
                                            lastActualFocusDiopters = fd;
                                        }
                                        Integer afState = result.get(CaptureResult.CONTROL_AF_STATE);
                                        if (afState != null) {
                                            lastAfState = afState;
                                        }
                                        if (!triggered[0]) {
                                            return;
                                        }
                                        long sinceTrig = System.currentTimeMillis() - triggerMs[0];
                                        int st = (afState != null) ? afState : -1;
                                        Integer lensState = result.get(CaptureResult.LENS_STATE);
                                        if (st == CaptureResult.CONTROL_AF_STATE_FOCUSED_LOCKED) {
                                            completeFocusLock(true, "AF locked on 1-LED target (" + sinceTrig + " ms)");
                                        } else if (st == CaptureResult.CONTROL_AF_STATE_NOT_FOCUSED_LOCKED && sinceTrig >= 500L) {
                                            completeFocusLock(false, "AF finished unlocked state=" + st + " (" + sinceTrig + " ms)");
                                        } else if (sinceTrig >= 1200L
                                                && lastActualFocusDiopters > 0.0f
                                                && lensState != null
                                                && lensState == CaptureResult.LENS_STATE_STATIONARY) {
                                            completeFocusLock(true, "AF settled stationary state=" + st + " (" + sinceTrig + " ms)");
                                        }
                                    }
                                };

                                previewSession.setRepeatingRequest(pb.build(), afCb, bgHandler);

                                bgHandler.postDelayed(new Runnable() {
                                    @Override
                                    public void run() {
                                        if (!afLockInProgress || previewSession == null || cameraDevice == null) {
                                            return;
                                        }
                                        try {
                                            CaptureRequest.Builder tb = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                            tb.addTarget(previewSurface);
                                            tb.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                                            tb.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                                            tb.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_AUTO);
                                            tb.set(CaptureRequest.CONTROL_AF_TRIGGER, CaptureRequest.CONTROL_AF_TRIGGER_START);
                                            triggered[0] = true;
                                            triggerMs[0] = System.currentTimeMillis();
                                            previewSession.capture(tb.build(), afCb, bgHandler);
                                        } catch (Exception exc) {
                                            Log.e(TAG, "AF trigger failed", exc);
                                            completeFocusLock(false, "AF trigger error: " + exc.getMessage());
                                        }
                                    }
                                }, 250L);

                                focusTimeoutRunnable = new Runnable() {
                                    @Override
                                    public void run() {
                                        completeFocusLock(false, "AF timeout after " + requestedFocusTimeoutMs + " ms");
                                    }
                                };
                                bgHandler.postDelayed(focusTimeoutRunnable, requestedFocusTimeoutMs);
                            } catch (Exception exc) {
                                Log.e(TAG, "startFocusLockSession repeating failed", exc);
                                completeFocusLock(false, "AF session failed: " + exc.getMessage());
                            }
                        }

                        @Override
                        public void onConfigureFailed(CameraCaptureSession session) {
                            completeFocusLock(false, "AF preview session configure failed");
                        }
                    });
            cameraDevice.createCaptureSession(cfg);
        } catch (Exception exc) {
            Log.e(TAG, "startFocusLockSession failed", exc);
            completeFocusLock(false, "startFocusLockSession failed: " + exc.getMessage());
        }
    }

    private void completeFocusLock(boolean converged, String reason) {
        if (!afLockInProgress) {
            return;
        }
        afLockInProgress = false;
        if (focusTimeoutRunnable != null && bgHandler != null) {
            bgHandler.removeCallbacks(focusTimeoutRunnable);
            focusTimeoutRunnable = null;
        }

        float diopters = lastActualFocusDiopters;
        if (Float.isNaN(diopters) || diopters < 0.0f) {
            diopters = requestedFocusMeters > 0.0f ? (1.0f / requestedFocusMeters) : 2.5f;
        }
        Float minFocus = selectedChars != null
                ? selectedChars.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE)
                : null;
        if (minFocus != null && minFocus > 0.0f) {
            if (diopters > minFocus) {
                diopters = minFocus;
            }
            if (diopters < 0.0f) {
                diopters = 0.0f;
            }
        }
        lockedFocusDiopters = diopters;
        lastActualFocusDiopters = diopters;
        afLockedOk = converged;

        if (previewSession != null && cameraDevice != null && surfaceReady) {
            try {
                Surface previewSurface = surfaceView.getHolder().getSurface();
                CaptureRequest.Builder lb = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                lb.addTarget(previewSurface);
                lb.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                lb.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                lb.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
                lb.set(CaptureRequest.LENS_FOCUS_DISTANCE, lockedFocusDiopters);
                previewSession.setRepeatingRequest(lb.build(), null, bgHandler);
            } catch (Exception exc) {
                Log.w(TAG, "Failed holding locked focus on preview: " + exc.getMessage());
            }
        }

        float distM = lockedFocusDiopters > 0.01f ? (1.0f / lockedFocusDiopters) : 99.0f;
        updateHud(String.format(
                Locale.US,
                "FOCUS LOCKED: %.3fD (%.2fm) af=%s",
                lockedFocusDiopters,
                distM,
                converged ? "LOCKED" : "FALLBACK"));
        writeStatusJson("focus_locked", reason);
    }

    private void startPreviewOnlySession() {
        if (cameraDevice == null || !surfaceReady) {
            return;
        }
        closeActiveSessions();
        try {
            Surface previewSurface = surfaceView.getHolder().getSurface();
            List<OutputConfiguration> outputs = new ArrayList<>();
            outputs.add(new OutputConfiguration(previewSurface));
            SessionConfiguration cfg = new SessionConfiguration(
                    SessionConfiguration.SESSION_HIGH_SPEED,
                    outputs,
                    getBgExecutor(),
                    new CameraCaptureSession.StateCallback() {
                        @Override
                        public void onConfigured(CameraCaptureSession session) {
                            if (cameraDevice == null) {
                                return;
                            }
                            hsSession = (CameraConstrainedHighSpeedCaptureSession) session;
                            try {
                                CaptureRequest.Builder b = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);
                                b.addTarget(previewSurface);
                                applyManualCameraSettings(b, previewFpsRange);
                                List<CaptureRequest> burst = hsSession.createHighSpeedRequestList(b.build());
                                hsSession.setRepeatingBurst(burst, null, bgHandler);
                            } catch (Exception exc) {
                                Log.e(TAG, "Preview burst failed", exc);
                            }
                        }

                        @Override
                        public void onConfigureFailed(CameraCaptureSession session) {
                            updateHud("Preview session configure failed");
                        }
                    });
            cameraDevice.createCaptureSession(cfg);
        } catch (Exception exc) {
            Log.e(TAG, "startPreviewOnlySession failed", exc);
        }
    }

    private void startRecordingSession() {
        if (cameraDevice == null || !surfaceReady || isRecording) {
            return;
        }
        stopInProgress = false;
        closeActiveSessions();
        writeStatusJson("recording", "Starting high-speed capture");

        try {
            prepareMediaRecorder();
            final Surface previewSurface = surfaceView.getHolder().getSurface();
            final Surface recorderSurface = mediaRecorder.getSurface();

            List<OutputConfiguration> outputs = new ArrayList<>();
            outputs.add(new OutputConfiguration(previewSurface));
            outputs.add(new OutputConfiguration(recorderSurface));

            SessionConfiguration cfg = new SessionConfiguration(
                    SessionConfiguration.SESSION_HIGH_SPEED,
                    outputs,
                    getBgExecutor(),
                    new CameraCaptureSession.StateCallback() {
                        @Override
                        public void onConfigured(CameraCaptureSession session) {
                            if (cameraDevice == null) {
                                return;
                            }
                            hsSession = (CameraConstrainedHighSpeedCaptureSession) session;
                            try {
                                CaptureRequest.Builder b = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);
                                b.addTarget(previewSurface);
                                b.addTarget(recorderSurface);
                                applyManualCameraSettings(b, recordFpsRange);

                                firstSensorTimestampNs = 0L;
                                lastSensorTimestampNs = 0L;
                                recordedSensorFrames = 0L;

                                List<CaptureRequest> burst = hsSession.createHighSpeedRequestList(b.build());
                                hsSession.setRepeatingBurst(burst, new CameraCaptureSession.CaptureCallback() {
                                    @Override
                                    public void onCaptureCompleted(
                                            CameraCaptureSession session,
                                            CaptureRequest request,
                                            TotalCaptureResult result) {
                                        if (!isRecording) {
                                            return;
                                        }
                                        Long ts = result.get(CaptureResult.SENSOR_TIMESTAMP);
                                        if (ts != null) {
                                            if (firstSensorTimestampNs == 0L) {
                                                firstSensorTimestampNs = ts;
                                            }
                                            lastSensorTimestampNs = ts;
                                            recordedSensorFrames++;
                                        }
                                        Long exp = result.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                                        if (exp != null) {
                                            lastActualExposureNs = exp;
                                        }
                                        Integer isoVal = result.get(CaptureResult.SENSOR_SENSITIVITY);
                                        if (isoVal != null) {
                                            lastActualIso = isoVal;
                                        }
                                        Float foc = result.get(CaptureResult.LENS_FOCUS_DISTANCE);
                                        if (foc != null) {
                                            lastActualFocusDiopters = foc;
                                        }
                                    }
                                }, bgHandler);

                                bgHandler.postDelayed(new Runnable() {
                                    @Override
                                    public void run() {
                                        beginMediaRecorderStart();
                                    }
                                }, 200L);
                            } catch (Exception exc) {
                                Log.e(TAG, "High-speed burst setup failed", exc);
                                writeStatusJson("error", "High-speed burst failed: " + exc.getMessage());
                                cleanupRecorderOnError();
                                if (finishAfter) {
                                    finish();
                                }
                            }
                        }

                        @Override
                        public void onConfigureFailed(CameraCaptureSession session) {
                            Log.e(TAG, "High-speed session configure failed");
                            writeStatusJson("error", "High-speed session configure failed");
                            cleanupRecorderOnError();
                            if (finishAfter) {
                                finish();
                            }
                        }
                    });
            cameraDevice.createCaptureSession(cfg);
        } catch (Exception exc) {
            Log.e(TAG, "startRecordingSession failed", exc);
            writeStatusJson("error", "startRecordingSession failed: " + exc.getMessage());
            cleanupRecorderOnError();
            if (finishAfter) {
                finish();
            }
        }
    }

    private void beginMediaRecorderStart() {
        if (mediaRecorder == null || stopInProgress) {
            return;
        }
        try {
            firstSensorTimestampNs = 0L;
            lastSensorTimestampNs = 0L;
            recordedSensorFrames = 0L;
            recordStartWallMs = System.currentTimeMillis();
            mediaRecorder.start();
            isRecording = true;

            runOnUiThread(new Runnable() {
                @Override
                public void run() {
                    recordButton.setText("STOP");
                    updateHud(String.format(
                            Locale.US,
                            "REC %dx%d @ %dfps | %dms | exp=%dus ISO=%d focus=%.2fm",
                            selectedSize.getWidth(),
                            selectedSize.getHeight(),
                            selectedFps,
                            requestedDurationMs,
                            requestedExposureUs,
                            requestedIso,
                            requestedFocusMeters));
                }
            });

            stopRunnable = new Runnable() {
                @Override
                public void run() {
                    stopRecordingAndFinalize();
                }
            };
            bgHandler.postDelayed(stopRunnable, requestedDurationMs);
        } catch (Exception exc) {
            Log.e(TAG, "mediaRecorder.start failed", exc);
            writeStatusJson("error", "MediaRecorder.start failed: " + exc.getMessage());
            cleanupRecorderOnError();
            if (finishAfter) {
                finish();
            }
        }
    }

    private void applyManualCameraSettings(CaptureRequest.Builder builder, Range<Integer> fpsRange) {
        builder.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
        builder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, fpsRange);
        builder.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,
                CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
        builder.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF);
        builder.set(CaptureRequest.CONTROL_AWB_MODE, CaptureRequest.CONTROL_AWB_MODE_DAYLIGHT);
        builder.set(CaptureRequest.CONTROL_AWB_LOCK, Boolean.TRUE);

        long maxFrameDurNs = 1000000000L / Math.max(1, fpsRange.getUpper());

        if (requestedExposureUs > 0) {
            long expNs = requestedExposureUs * 1000L;
            Range<Long> expRange = selectedChars.get(CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE);
            if (expRange != null) {
                long upper = Math.min(expRange.getUpper(), maxFrameDurNs);
                if (expNs < expRange.getLower()) {
                    expNs = expRange.getLower();
                }
                if (expNs > upper) {
                    expNs = upper;
                }
            }
            int isoVal = requestedIso;
            Range<Integer> isoRange = selectedChars.get(CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE);
            if (isoRange != null) {
                if (isoVal < isoRange.getLower()) {
                    isoVal = isoRange.getLower();
                }
                if (isoVal > isoRange.getUpper()) {
                    isoVal = isoRange.getUpper();
                }
            }
            builder.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_OFF);
            builder.set(CaptureRequest.SENSOR_EXPOSURE_TIME, expNs);
            builder.set(CaptureRequest.SENSOR_SENSITIVITY, isoVal);
            builder.set(CaptureRequest.SENSOR_FRAME_DURATION, maxFrameDurNs);
        } else {
            builder.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
        }

        Float minFocus = selectedChars.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE);
        if (lockedFocusDiopters >= 0.0f && minFocus != null && minFocus > 0.0f) {
            float diopters = lockedFocusDiopters;
            if (diopters < 0.0f) {
                diopters = 0.0f;
            }
            if (diopters > minFocus) {
                diopters = minFocus;
            }
            builder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
            builder.set(CaptureRequest.LENS_FOCUS_DISTANCE, diopters);
        } else if (requestedFocusMeters > 0.0f) {
            float diopters = 1.0f / requestedFocusMeters;
            if (minFocus != null && minFocus > 0.0f) {
                if (diopters < 0.0f) {
                    diopters = 0.0f;
                }
                if (diopters > minFocus) {
                    diopters = minFocus;
                }
                builder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF);
                builder.set(CaptureRequest.LENS_FOCUS_DISTANCE, diopters);
            } else {
                builder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
            }
        } else {
            builder.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO);
        }
    }

    private String resolveFileName() {
        if (!requestedOutputName.isEmpty()) {
            String safe = new File(requestedOutputName).getName();
            if (!safe.toLowerCase(Locale.US).endsWith(".mp4")) {
                safe = safe + ".mp4";
            }
            return safe;
        }
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        return "g2g_" + stamp + "_" + selectedFps + "fps.mp4";
    }

    private void prepareMediaRecorder() throws Exception {
        releaseMediaRecorder();
        String fileName = resolveFileName();

        mediaRecorder = new MediaRecorder();
        mediaRecorder.setVideoSource(MediaRecorder.VideoSource.SURFACE);
        mediaRecorder.setOutputFormat(MediaRecorder.OutputFormat.MPEG_4);
        mediaRecorder.setVideoEncoder(MediaRecorder.VideoEncoder.H264);
        mediaRecorder.setVideoSize(selectedSize.getWidth(), selectedSize.getHeight());
        mediaRecorder.setVideoFrameRate(selectedFps);
        mediaRecorder.setVideoEncodingBitRate(requestedBitrate);

        boolean usedMediaStore = false;
        if (Build.VERSION.SDK_INT >= 29) {
            try {
                ContentResolver resolver = getContentResolver();
                String relPath = Environment.DIRECTORY_MOVIES + "/" + currentRelativeSubdir;
                resolver.delete(
                        MediaStore.Video.Media.EXTERNAL_CONTENT_URI,
                        MediaStore.Video.Media.DISPLAY_NAME + "=? AND " + MediaStore.Video.Media.RELATIVE_PATH + "=?",
                        new String[]{fileName, relPath + "/"});

                ContentValues values = new ContentValues();
                values.put(MediaStore.Video.Media.DISPLAY_NAME, fileName);
                values.put(MediaStore.Video.Media.MIME_TYPE, "video/mp4");
                values.put(MediaStore.Video.Media.RELATIVE_PATH, relPath);
                values.put(MediaStore.Video.Media.IS_PENDING, 1);

                mediaStoreUri = resolver.insert(MediaStore.Video.Media.EXTERNAL_CONTENT_URI, values);
                if (mediaStoreUri != null) {
                    mediaStorePfd = resolver.openFileDescriptor(mediaStoreUri, "rw");
                    if (mediaStorePfd != null) {
                        mediaRecorder.setOutputFile(mediaStorePfd.getFileDescriptor());
                        currentOutputPath = queryMediaStorePath(mediaStoreUri, "/sdcard/" + relPath + "/" + fileName);
                        usedMediaStore = true;
                    }
                }
            } catch (Exception exc) {
                Log.w(TAG, "MediaStore output fallback to app external dir: " + exc.getMessage());
                closeMediaStoreHandles();
            }
        }

        if (!usedMediaStore) {
            File extMovies = getExternalFilesDir(Environment.DIRECTORY_MOVIES);
            if (extMovies == null) {
                extMovies = getFilesDir();
            }
            File outDir = new File(extMovies, currentRelativeSubdir);
            if (!outDir.exists()) {
                outDir.mkdirs();
            }
            File outFile = new File(outDir, fileName);
            currentOutputPath = outFile.getAbsolutePath();
            mediaRecorder.setOutputFile(currentOutputPath);
        }

        mediaRecorder.prepare();
    }

    private String queryMediaStorePath(Uri uri, String fallback) {
        Cursor c = null;
        try {
            c = getContentResolver().query(
                    uri,
                    new String[]{MediaStore.Video.Media.DATA, MediaStore.Video.Media.DISPLAY_NAME},
                    null,
                    null,
                    null);
            if (c != null && c.moveToFirst()) {
                int dataIdx = c.getColumnIndex(MediaStore.Video.Media.DATA);
                if (dataIdx >= 0) {
                    String p = c.getString(dataIdx);
                    if (p != null && !p.isEmpty()) {
                        return p;
                    }
                }
                int nameIdx = c.getColumnIndex(MediaStore.Video.Media.DISPLAY_NAME);
                if (nameIdx >= 0) {
                    String actualName = c.getString(nameIdx);
                    if (actualName != null && !actualName.isEmpty()) {
                        return "/sdcard/" + Environment.DIRECTORY_MOVIES + "/" + currentRelativeSubdir + "/" + actualName;
                    }
                }
            }
        } catch (Exception ignored) {
        } finally {
            if (c != null) {
                c.close();
            }
        }
        return fallback;
    }

    private void stopRecordingAndFinalize() {
        if (!isRecording || stopInProgress) {
            return;
        }
        stopInProgress = true;
        if (stopRunnable != null && bgHandler != null) {
            bgHandler.removeCallbacks(stopRunnable);
            stopRunnable = null;
        }
        isRecording = false;

        try {
            if (hsSession != null) {
                try {
                    hsSession.stopRepeating();
                } catch (Exception ignored) {
                }
                try {
                    hsSession.abortCaptures();
                } catch (Exception ignored) {
                }
            }
            try {
                Thread.sleep(60);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }

            if (mediaRecorder != null) {
                mediaRecorder.stop();
            }
        } catch (Exception exc) {
            Log.e(TAG, "Error stopping MediaRecorder", exc);
            writeStatusJson("error", "MediaRecorder.stop failed: " + exc.getMessage());
            cleanupRecorderOnError();
            if (finishAfter) {
                finish();
            }
            return;
        }

        releaseMediaRecorder();
        finalizeMediaStoreEntry();
        closeActiveSessions();

        long elapsedMs = System.currentTimeMillis() - recordStartWallMs;
        writeStatusJson("done", "Recorded successfully (" + elapsedMs + " ms)");

        runOnUiThread(new Runnable() {
            @Override
            public void run() {
                recordButton.setText("REC");
                updateHud("DONE -> " + currentOutputPath);
            }
        });

        if (finishAfter) {
            bgHandler.postDelayed(new Runnable() {
                @Override
                public void run() {
                    closeCameraAndRecorderSync();
                    finish();
                }
            }, 150L);
        } else {
            startPreviewOnlySession();
        }
    }

    private void finalizeMediaStoreEntry() {
        if (Build.VERSION.SDK_INT >= 29 && mediaStoreUri != null) {
            try {
                ContentValues done = new ContentValues();
                done.put(MediaStore.Video.Media.IS_PENDING, 0);
                getContentResolver().update(mediaStoreUri, done, null, null);
                String fallback = "/sdcard/" + Environment.DIRECTORY_MOVIES + "/" + currentRelativeSubdir + "/" + resolveFileName();
                currentOutputPath = queryMediaStorePath(mediaStoreUri, fallback);
            } catch (Exception exc) {
                Log.w(TAG, "Failed clearing IS_PENDING: " + exc.getMessage());
            }
        }
        closeMediaStoreHandles();
    }

    private void closeMediaStoreHandles() {
        if (mediaStorePfd != null) {
            try {
                mediaStorePfd.close();
            } catch (Exception ignored) {
            }
            mediaStorePfd = null;
        }
        mediaStoreUri = null;
    }

    private void releaseMediaRecorder() {
        if (mediaRecorder != null) {
            try {
                mediaRecorder.reset();
            } catch (Exception ignored) {
            }
            try {
                mediaRecorder.release();
            } catch (Exception ignored) {
            }
            mediaRecorder = null;
        }
    }

    private void cleanupRecorderOnError() {
        isRecording = false;
        releaseMediaRecorder();
        if (Build.VERSION.SDK_INT >= 29 && mediaStoreUri != null) {
            try {
                getContentResolver().delete(mediaStoreUri, null, null);
            } catch (Exception ignored) {
            }
        }
        closeMediaStoreHandles();
        closeActiveSessions();
    }

    private void closeCameraAndRecorderSync() {
        closeActiveSessions();
        releaseMediaRecorder();
        closeMediaStoreHandles();
        if (cameraDevice != null) {
            try {
                cameraDevice.close();
            } catch (Exception ignored) {
            }
            cameraDevice = null;
        }
    }

    private void updateHud(final String message) {
        runOnUiThread(new Runnable() {
            @Override
            public void run() {
                if (hudText != null) {
                    hudText.setText(message);
                }
            }
        });
    }

    private String escapeJson(String s) {
        if (s == null) {
            return "";
        }
        return s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ").replace("\r", " ");
    }

    private void writeStatusJson(String status, String message) {
        double measuredFps = 0.0;
        if (recordedSensorFrames > 1 && lastSensorTimestampNs > firstSensorTimestampNs) {
            double spanSec = (lastSensorTimestampNs - firstSensorTimestampNs) / 1e9;
            if (spanSec > 0.0) {
                measuredFps = (recordedSensorFrames - 1) / spanSec;
            }
        }
        double actualExposureUs = lastActualExposureNs / 1000.0;
        String json = String.format(
                Locale.US,
                "{\"status\":\"%s\",\"message\":\"%s\",\"output_path\":\"%s\",\"camera_id\":\"%s\","
                        + "\"width\":%d,\"height\":%d,\"target_fps\":%d,\"measured_sensor_fps\":%.3f,"
                        + "\"sensor_frames\":%d,\"requested_exposure_us\":%d,\"actual_exposure_us\":%.1f,"
                        + "\"requested_iso\":%d,\"actual_iso\":%d,\"requested_focus_m\":%.3f,"
                        + "\"actual_focus_diopters\":%.3f,\"locked_focus_diopters\":%.3f,"
                        + "\"af_locked\":%s,\"af_state\":%d,\"timestamp_ms\":%d}\n",
                escapeJson(status),
                escapeJson(message),
                escapeJson(currentOutputPath),
                escapeJson(selectedCameraId),
                selectedSize.getWidth(),
                selectedSize.getHeight(),
                selectedFps,
                measuredFps,
                recordedSensorFrames,
                requestedExposureUs,
                actualExposureUs,
                requestedIso,
                lastActualIso,
                requestedFocusMeters,
                lastActualFocusDiopters,
                lockedFocusDiopters,
                afLockedOk ? "true" : "false",
                lastAfState,
                System.currentTimeMillis());

        Log.i(TAG, "G2G_STATUS " + json.trim());
        try {
            File extDir = getExternalFilesDir(null);
            if (extDir != null) {
                if (!extDir.exists()) {
                    extDir.mkdirs();
                }
                File out = new File(extDir, "last_capture.json");
                FileOutputStream fos = new FileOutputStream(out);
                try {
                    fos.write(json.getBytes(StandardCharsets.UTF_8));
                } finally {
                    fos.close();
                }
            }
        } catch (Exception exc) {
            Log.e(TAG, "Failed writing last_capture.json", exc);
        }
    }
}
