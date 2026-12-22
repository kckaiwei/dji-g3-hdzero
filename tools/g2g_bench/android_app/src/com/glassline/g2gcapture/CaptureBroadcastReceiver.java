package com.glassline.g2gcapture;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.util.Log;

public class CaptureBroadcastReceiver extends BroadcastReceiver {
    private static final String TAG = "G2GCaptureReceiver";
    public static final String ACTION_CAPTURE = "com.glassline.g2gcapture.ACTION_CAPTURE";
    public static final String ACTION_FOCUS_LOCK = "com.glassline.g2gcapture.ACTION_FOCUS_LOCK";
    public static final String ACTION_STOP = "com.glassline.g2gcapture.ACTION_STOP";

    @Override
    public void onReceive(Context context, Intent intent) {
        if (intent == null || intent.getAction() == null) {
            return;
        }
        String action = intent.getAction();
        Log.i(TAG, "Received broadcast: " + action);

        if (ACTION_STOP.equals(action)) {
            CaptureActivity active = CaptureActivity.getActiveInstance();
            if (active != null) {
                active.requestStopFromExternal();
            }
            return;
        }

        if (ACTION_CAPTURE.equals(action) || ACTION_FOCUS_LOCK.equals(action)) {
            Intent launch = new Intent(context, CaptureActivity.class);
            launch.setAction(action);
            if (intent.getExtras() != null) {
                launch.putExtras(intent.getExtras());
            }
            if (ACTION_CAPTURE.equals(action) && !launch.hasExtra("auto_record")) {
                launch.putExtra("auto_record", true);
            }
            if (ACTION_FOCUS_LOCK.equals(action) && !launch.hasExtra("focus_lock_only")) {
                launch.putExtra("focus_lock_only", true);
            }
            launch.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK | Intent.FLAG_ACTIVITY_SINGLE_TOP);
            try {
                context.startActivity(launch);
            } catch (Exception exc) {
                Log.e(TAG, "Failed to launch CaptureActivity from broadcast: " + exc.getMessage());
            }
        }
    }
}
