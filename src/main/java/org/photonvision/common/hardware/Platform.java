package org.photonvision.common.hardware;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.function.Supplier;
import org.photonvision.jni.CombinedRuntimeLoader;

@SuppressWarnings({"unused", "doclint"})
public enum Platform {

    WINDOWS_64("Windows x64", Platform::getUnknownModel, false, OSType.WINDOWS, true),
    LINUX_32("Linux x86", Platform::getUnknownModel, false, OSType.LINUX, true),
    LINUX_64("Linux x64", Platform::getUnknownModel, false, OSType.LINUX, true),
    LINUX_RASPBIAN32(
            "Linux Raspbian 32-bit",
            Platform::getLinuxDeviceTreeModel,
            true,
            OSType.LINUX,
            true),
    LINUX_RASPBIAN64(
            "Linux Raspbian 64-bit",
            Platform::getLinuxDeviceTreeModel,
            true,
            OSType.LINUX,
            true),
    LINUX_RK3588_64(
            "Linux AARCH 64-bit with RK3588",
            Platform::getLinuxDeviceTreeModel,
            false,
            OSType.LINUX,
            true),
    LINUX_QCS6490(
            "Linux AARCH 64-bit with QCS6490",
            Platform::getLinuxDeviceTreeModel,
            false,
            OSType.LINUX,
            true),
    LINUX_AARCH64(
            "Linux AARCH64",
            Platform::getLinuxDeviceTreeModel,
            false,
            OSType.LINUX,
            true),

    LINUX_ARM64(
            "Linux ARM64", Platform::getLinuxDeviceTreeModel, false, OSType.LINUX, true),

    WINDOWS_32("Windows x86", Platform::getUnknownModel, false, OSType.WINDOWS, false),
    MACOS("Mac OS", Platform::getUnknownModel, false, OSType.MACOS, false),
    LINUX_ARM32(
            "Linux ARM32", Platform::getUnknownModel, false, OSType.LINUX, false),
    UNKNOWN("Unsupported Platform", Platform::getUnknownModel, false, OSType.UNKNOWN, false);

    public enum OSType {
        WINDOWS,
        LINUX,
        MACOS,
        UNKNOWN
    }

    public final String description;
    public final String hardwareModel;
    public final boolean isPi;
    public final OSType osType;
    public final boolean isSupported;

    private static Platform currentPlatform = getCurrentPlatform();
    private static boolean override = false;

    Platform(
            String description,
            Supplier<String> getHardwareModel,
            boolean isPi,
            OSType osType,
            boolean isSupported) {
        this.description = description;
        this.hardwareModel = getHardwareModel.get();
        this.isPi = isPi;
        this.osType = osType;
        this.isSupported = isSupported;
    }

    public static void overridePlatform(Platform platform) {
        currentPlatform = platform;
        override = true;
    }

    public static boolean isLinux() {
        return currentPlatform.osType == OSType.LINUX;
    }

    public static boolean isRK3588() {
        return currentPlatform == LINUX_RK3588_64
                || Platform.isOrangePi()
                || Platform.isCoolPi4b()
                || Platform.isRock5C()
                || fileHasText("/proc/device-tree/compatible", "rk3588");
    }

    public static boolean isQCS6490() {
        return currentPlatform == LINUX_QCS6490 || Platform.isRubik();
    }

    public static boolean isRaspberryPi() {
        return currentPlatform.isPi;
    }

    public static String getPlatformName() {
        if (currentPlatform.equals(UNKNOWN)) {
            return UnknownPlatformString;
        } else {
            return currentPlatform.description;
        }
    }

    public static String getNativePlatform() {
        String platPath = CombinedRuntimeLoader.getPlatformPath();

        switch (platPath) {
            case "/linux/x86-64/":
                return "linuxx86-64";
            case "/windows/x86-64/":
                return "winx86-64";
            case "/linux/arm64/":
                return "linuxarm64";
            default:
                return "";
        }
    }

    public static String getHardwareModel() {
        return currentPlatform.hardwareModel;
    }

    public static boolean isSupported() {
        return currentPlatform.isSupported;
    }

    public static boolean isAthena() {
        File runRobotFile = new File("/usr/local/frc/bin/frcRunRobot.sh");
        return runRobotFile.exists();
    }

    public static boolean isWindows() {
        var p = getCurrentPlatform();
        return (p == WINDOWS_32 || p == WINDOWS_64);
    }

    private static final String OS_NAME = System.getProperty("os.name");
    private static final String OS_ARCH = System.getProperty("os.arch");
    private static final String UnknownPlatformString =
            String.format("Unknown Platform. OS: %s, Architecture: %s", OS_NAME, OS_ARCH);
    private static final String UnknownDeviceModelString = "Unknown";

    public static Platform getCurrentPlatform() {
        if (override) {
            return currentPlatform;
        }

        String OS_NAME;
        if (Platform.OS_NAME != null) {
            OS_NAME = Platform.OS_NAME;
        } else {
            OS_NAME = System.getProperty("os.name");
        }

        String OS_ARCH;
        if (Platform.OS_ARCH != null) {
            OS_ARCH = Platform.OS_ARCH;
        } else {
            OS_ARCH = System.getProperty("os.arch");
        }

        if (OS_NAME.startsWith("Windows")) {
            if (OS_ARCH.equals("x86") || OS_ARCH.equals("i386")) {
                return WINDOWS_32;
            } else if (OS_ARCH.equals("amd64") || OS_ARCH.equals("x86_64")) {
                return WINDOWS_64;
            } else {

                return UNKNOWN;
            }
        }

        if (OS_NAME.startsWith("Mac")) {

            return MACOS;
        }

        if (OS_NAME.startsWith("Linux")) {
            if (isPiSBC()) {
                if (OS_ARCH.equals("arm") || OS_ARCH.equals("arm32")) {
                    return LINUX_RASPBIAN32;
                } else if (OS_ARCH.equals("aarch64") || OS_ARCH.equals("arm64")) {
                    return LINUX_RASPBIAN64;
                } else {

                    return UNKNOWN;
                }
            } else if (isJetsonSBC()) {
                if (OS_ARCH.equals("aarch64") || OS_ARCH.equals("arm64")) {

                    return LINUX_AARCH64;
                } else {

                    return UNKNOWN;
                }
            } else if (OS_ARCH.equals("amd64") || OS_ARCH.equals("x86_64")) {
                return LINUX_64;
            } else if (OS_ARCH.equals("x86") || OS_ARCH.equals("i386")) {
                return LINUX_32;
            } else if (OS_ARCH.equals("aarch64") || OS_ARCH.equals("arm64")) {

                if (isRK3588()) {
                    return LINUX_RK3588_64;
                } else if (isQCS6490()) {
                    return LINUX_QCS6490;

                } else {
                    return LINUX_AARCH64;
                }
            } else if (OS_ARCH.equals("arm") || OS_ARCH.equals("arm32")) {
                return LINUX_ARM32;
            } else {

                return Platform.UNKNOWN;
            }
        }

        return Platform.UNKNOWN;
    }

    private static boolean isPiSBC() {
        return fileHasText("/proc/cpuinfo", "Raspberry Pi");
    }

    private static boolean isOrangePi() {
        return fileHasText("/proc/device-tree/model", "Orange Pi 5");
    }

    private static boolean isRock5C() {
        return fileHasText("/proc/device-tree/model", "ROCK 5C");
    }

    private static boolean isCoolPi4b() {
        return fileHasText("/proc/device-tree/model", "CoolPi 4B");
    }

    private static boolean isJetsonSBC() {

        return fileHasText("/proc/device-tree/model", "NVIDIA Jetson");
    }

    private static boolean isRubik() {
        return fileHasText("/proc/device-tree/model", "RUBIK");
    }

    static String getLinuxDeviceTreeModel() {
        var deviceTreeModelPath = Paths.get("/proc/device-tree/model");
        try {
            if (Files.exists(deviceTreeModelPath)) {
                return Files.readString(deviceTreeModelPath).trim();
            }
        } catch (Exception ex) {
            return UnknownDeviceModelString;
        }
        return UnknownDeviceModelString;
    }

    static String getUnknownModel() {
        return UnknownDeviceModelString;
    }

    private static boolean isStretch() {

        return fileHasText("/etc/os-release", "Stretch");
    }

    private static boolean isBuster() {

        return fileHasText("/etc/os-release", "Buster");
    }

    private static boolean fileHasText(String filename, String text) {
        try (BufferedReader reader = Files.newBufferedReader(Paths.get(filename))) {
            while (true) {
                String value = reader.readLine();
                if (value == null) {
                    return false;

                } else if (value.contains(text)) {
                    return true;
                }
            }
        } catch (IOException ex) {
            return false;
        }
    }
}
