package org.photonvision.jni;

import org.wpilib.util.RawFrame;
import org.wpilib.util.TimestampSource;

public class CscoreExtras {

    public static native long grabRawSinkFrameTimeoutLastTime(
            int sink, long framePtr, double timeout, long lastFrameTime);

    public static native long wrapRawFrame(long rawFramePtr);

    private static native int getTimestampSourceNative(long rawFramePtr);

    public static TimestampSource getTimestampSource(RawFrame frame) {
        return TimestampSource.getFromInt(getTimestampSourceNative(frame.getNativeObj()));
    }
}
