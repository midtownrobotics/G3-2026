package org.photonvision.jni;

import java.io.IOException;
import org.opencv.core.Core;
import org.wpilib.datalog.DataLogJNI;
import org.wpilib.hardware.hal.JNIWrapper;
import org.wpilib.math.jni.WPIMathJNI;
import org.wpilib.net.WPINetJNI;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.util.WPIUtilJNI;
import org.wpilib.vision.apriltag.jni.AprilTagJNI;
import org.wpilib.vision.camera.CameraServerJNI;
import org.wpilib.vision.camera.OpenCvLoader;

public class LibraryLoader {
    private static boolean hasWpiLoaded = false;
    private static boolean hasTargetingLoaded = false;

    public static boolean loadWpiLibraries() {
        if (hasWpiLoaded) return true;

        NetworkTablesJNI.Helper.setExtractOnStaticLoad(false);
        WPIUtilJNI.Helper.setExtractOnStaticLoad(false);
        DataLogJNI.Helper.setExtractOnStaticLoad(false);
        CameraServerJNI.Helper.setExtractOnStaticLoad(false);
        OpenCvLoader.Helper.setExtractOnStaticLoad(false);
        JNIWrapper.Helper.setExtractOnStaticLoad(false);
        WPINetJNI.Helper.setExtractOnStaticLoad(false);
        WPIMathJNI.Helper.setExtractOnStaticLoad(false);
        AprilTagJNI.Helper.setExtractOnStaticLoad(false);
        try {

            CombinedRuntimeLoader.loadLibraries(LibraryLoader.class, "wpiutiljni");
            WPIUtilJNI.checkMsvcRuntime();
            CombinedRuntimeLoader.loadLibraries(
                    LibraryLoader.class,
                    "wpimathjni",
                    "ntcorejni",
                    "wpinetjni",
                    "wpiHaljni",
                    "cscorejni",
                    "datalogjni",
                    "apriltagjni");

            CombinedRuntimeLoader.loadLibraries(LibraryLoader.class, Core.NATIVE_LIBRARY_NAME);
            hasWpiLoaded = true;
        } catch (IOException e) {
            e.printStackTrace();
            hasWpiLoaded = false;
        }

        return hasWpiLoaded;
    }

    public static boolean loadTargeting() {
        if (hasTargetingLoaded) return true;
        try {
            CombinedRuntimeLoader.loadLibraries(LibraryLoader.class, "photontargetingJNI");
            hasTargetingLoaded = true;
        } catch (IOException e) {
            e.printStackTrace();
            hasTargetingLoaded = false;
        }
        return hasTargetingLoaded;
    }
}
