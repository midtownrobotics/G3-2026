package org.photonvision;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.opencv.core.Core;
import org.photonvision.common.hardware.VisionLEDMode;
import org.photonvision.common.networktables.PacketSubscriber;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.timesync.TimeSyncSingleton;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.*;
import org.wpilib.math.util.Nat;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.BooleanSubscriber;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.IntegerEntry;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.MultiSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringSubscriber;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.UsageReporting;

public class PhotonCamera implements AutoCloseable {
    private static int InstanceCount = 1;
    public static final String kTableName = "photonvision";
    private static final String PHOTON_ALERT_GROUP = "PhotonAlerts";

    private final NetworkTable cameraTable;
    PacketSubscriber<PhotonPipelineResult> resultSubscriber;
    BooleanPublisher driverModePublisher;
    BooleanSubscriber driverModeSubscriber;
    IntegerPublisher fpsLimitPublisher;
    IntegerSubscriber fpsLimitSubscriber;
    BooleanSubscriber enabledSubscriber;
    BooleanPublisher enabledPublisher;
    StringSubscriber versionEntry;
    IntegerEntry inputSaveImgEntry, outputSaveImgEntry;
    IntegerPublisher pipelineIndexRequest, ledModeRequest;
    IntegerSubscriber pipelineIndexState, ledModeState;
    IntegerSubscriber heartbeatSubscriber;
    DoubleArraySubscriber cameraIntrinsicsSubscriber;
    DoubleArraySubscriber cameraDistortionSubscriber;
    MultiSubscriber topicNameSubscriber;
    NetworkTable rootPhotonTable;

    @Override
    public void close() {
        resultSubscriber.close();
        driverModePublisher.close();
        driverModeSubscriber.close();
        fpsLimitPublisher.close();
        fpsLimitSubscriber.close();
        enabledPublisher.close();
        enabledSubscriber.close();
        versionEntry.close();
        inputSaveImgEntry.close();
        outputSaveImgEntry.close();
        pipelineIndexRequest.close();
        pipelineIndexState.close();
        ledModeRequest.close();
        ledModeState.close();
        pipelineIndexRequest.close();
        cameraIntrinsicsSubscriber.close();
        cameraDistortionSubscriber.close();
        topicNameSubscriber.close();
    }

    private final String path;
    private final String name;

    private static boolean VERSION_CHECK_ENABLED = true;
    private static long VERSION_CHECK_INTERVAL = 5;
    double lastVersionCheckTime = 0;

    private long prevHeartbeatValue = -1;
    private double prevHeartbeatChangeTime = 0;
    private static final double HEARTBEAT_DEBOUNCE_SEC = 0.5;

    double prevTimeSyncWarnTime = 0;
    private static final double WARN_DEBOUNCE_SEC = 5;

    private final Alert disconnectAlert;
    private final Alert timesyncAlert;

    public static void setVersionCheckEnabled(boolean enabled) {
        VERSION_CHECK_ENABLED = enabled;
    }

    public PhotonCamera(NetworkTableInstance instance, String cameraName) {
        name = cameraName;
        disconnectAlert =
                new Alert(
                        PHOTON_ALERT_GROUP,
                        "disconnected-" + InstanceCount,
                        "PhotonCamera '" + name + "' is disconnected.",
                        Alert.Level.MEDIUM);
        timesyncAlert =
                new Alert(PHOTON_ALERT_GROUP, "timesync-" + InstanceCount, "", Alert.Level.MEDIUM);
        rootPhotonTable = instance.getTable(kTableName);
        this.cameraTable = rootPhotonTable.getSubTable(cameraName);
        path = cameraTable.getPath();
        var rawBytesEntry =
                cameraTable
                        .getRawTopic("rawBytes")
                        .subscribe(
                                PhotonPipelineResult.photonStruct.getTypeString(),
                                new byte[0],
                                PubSubOption.periodic(0.01),
                                PubSubOption.SEND_ALL,
                                PubSubOption.pollStorage(20));
        resultSubscriber = new PacketSubscriber<>(rawBytesEntry, PhotonPipelineResult.photonStruct);
        driverModePublisher = cameraTable.getBooleanTopic("driverModeRequest").publish();
        driverModeSubscriber = cameraTable.getBooleanTopic("driverMode").subscribe(false);
        fpsLimitPublisher = cameraTable.getIntegerTopic("fpsLimitRequest").publish();
        fpsLimitSubscriber = cameraTable.getIntegerTopic("fpsLimit").subscribe(-1);
        enabledPublisher = cameraTable.getBooleanTopic("enabledRequest").publish();
        enabledSubscriber = cameraTable.getBooleanTopic("enabled").subscribe(true);
        inputSaveImgEntry = cameraTable.getIntegerTopic("inputSaveImgCmd").getEntry(0);
        outputSaveImgEntry = cameraTable.getIntegerTopic("outputSaveImgCmd").getEntry(0);
        pipelineIndexRequest = cameraTable.getIntegerTopic("pipelineIndexRequest").publish();
        pipelineIndexState = cameraTable.getIntegerTopic("pipelineIndexState").subscribe(0);
        heartbeatSubscriber = cameraTable.getIntegerTopic("heartbeat").subscribe(-1);
        cameraIntrinsicsSubscriber =
                cameraTable.getDoubleArrayTopic("cameraIntrinsics").subscribe(null);
        cameraDistortionSubscriber =
                cameraTable.getDoubleArrayTopic("cameraDistortion").subscribe(null);

        ledModeRequest = rootPhotonTable.getIntegerTopic("ledModeRequest").publish();
        ledModeState = rootPhotonTable.getIntegerTopic("ledModeState").subscribe(-1);
        versionEntry = rootPhotonTable.getStringTopic("version").subscribe("");

        topicNameSubscriber =
                new MultiSubscriber(instance, new String[] {"/photonvision/"}, PubSubOption.TOPICS_ONLY);

        InstanceCount++;
        UsageReporting.reportUsage("PhotonVision/PhotonCamera", Integer.toString(InstanceCount));

        TimeSyncSingleton.load();

        verifyDependencies();
    }

    static void verifyDependencies() {

        if (!Core.VERSION.equals(PhotonVersion.opencvTargetVersion.split("-")[1])) {
            String bfw = """

                    >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>\s
                    >>> !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\s
                    >>>                                          \s
                    >>> You are running an incompatible version  \s
                    >>> of PhotonVision !                        \s
                    >>>                                          \s
                    >>> PhotonLib """
                    + PhotonVersion.versionString
                    + " is built for OpenCV "
                    + PhotonVersion.opencvTargetVersion
                    + "\n"
                    + ">>> but you are using OpenCV "
                    + Core.VERSION
                    + """
                    \n>>>                                          \s
                    >>> This is neither tested nor supported.    \s
                    >>> You MUST update WPILib, PhotonLib, or both.
                    >>> Check `./gradlew dependencies` and ensure\s
                    >>> all mentions of OpenCV match the version \s
                    >>> that PhotonLib was built for. If you find a
                    >>> a mismatched version in a dependency, you\s
                    >>> must take steps to update the version of \s
                    >>> OpenCV used in that dependency. If you do\s
                    >>> not control that dependency and an updated\s
                    >>> version is not available, contact the    \s
                    >>> developers of that dependency.           \s
                    >>>                                          \s
                    >>> Your code will now crash.                \s
                    >>> We hope your day gets better.            \s
                    >>>                                          \s
                    >>> !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\s
                    >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>\s
                    """;

            DriverStationErrors.reportWarning(bfw, false);
            DriverStationErrors.reportError(bfw, false);
            throw new UnsupportedOperationException(bfw);
        }
    }

    public PhotonCamera(String cameraName) {
        this(NetworkTableInstance.getDefault(), cameraName);
    }

    public List<PhotonPipelineResult> getAllUnreadResults() {
        verifyVersion();
        updateDisconnectAlert();

        var changes = resultSubscriber.getAllChanges();
        List<PhotonPipelineResult> ret = new ArrayList<>(changes.size());
        for (var c : changes) {
            var result = c.value;
            checkTimeSyncOrWarn(result);
            ret.add(result);
        }

        return ret;
    }

    @Deprecated(since = "2024", forRemoval = true)
    public PhotonPipelineResult getLatestResult() {
        verifyVersion();
        updateDisconnectAlert();

        var ret = resultSubscriber.get();

        if (ret.timestamp == 0) return new PhotonPipelineResult();

        var result = ret.value;

        checkTimeSyncOrWarn(result);

        return result;
    }

    private void updateDisconnectAlert() {
        disconnectAlert.set(!isConnected());
    }

    private void checkTimeSyncOrWarn(PhotonPipelineResult result) {
        if (result.metadata.timeSinceLastPong > 5L * 1000000000L) {
            String warningText =
                    "PhotonVision coprocessor at path "
                            + path
                            + " is not connected to the TimeSyncServer? It's been "
                            + String.format("%.2f", result.metadata.timeSinceLastPong / 1e9)
                            + "s since the coprocessor last heard a pong.";

            timesyncAlert.setText(warningText);
            timesyncAlert.set(true);

            if (Timer.getMonotonicTimestamp() > (prevTimeSyncWarnTime + WARN_DEBOUNCE_SEC)) {
                prevTimeSyncWarnTime = Timer.getMonotonicTimestamp();

                DriverStationErrors.reportWarning(
                        warningText
                                + "\n\nCheck /photonvision/.timesync/{COPROCESSOR_HOSTNAME} for more information.",
                        false);
            }
        } else {

            prevTimeSyncWarnTime = 0;
            timesyncAlert.set(false);
        }
    }

    public boolean getDriverMode() {
        return driverModeSubscriber.get();
    }

    public void setDriverMode(boolean driverMode) {
        driverModePublisher.set(driverMode);
    }

    public int getFPSLimit() {
        return (int) fpsLimitSubscriber.get();
    }

    public void setFPSLimit(int fps) {
        fpsLimitPublisher.set(fps);
    }

    public void setEnabled(boolean enabled) {
        enabledPublisher.set(enabled);
    }

    public boolean getEnabled() {
        return enabledSubscriber.get();
    }

    public void takeInputSnapshot() {
        inputSaveImgEntry.set(inputSaveImgEntry.get() + 1);
    }

    public void takeOutputSnapshot() {
        outputSaveImgEntry.set(outputSaveImgEntry.get() + 1);
    }

    public int getPipelineIndex() {
        return (int) pipelineIndexState.get(0);
    }

    public void setPipelineIndex(int index) {
        pipelineIndexRequest.set(index);
    }

    public VisionLEDMode getLEDMode() {
        int value = (int) ledModeState.get(-1);
        return switch (value) {
            case 0 -> VisionLEDMode.kOff;
            case 1 -> VisionLEDMode.kOn;
            case 2 -> VisionLEDMode.kBlink;
            default -> VisionLEDMode.kDefault;
        };
    }

    public void setLED(VisionLEDMode led) {
        ledModeRequest.set(led.value);
    }

    public String getName() {
        return name;
    }

    public boolean isConnected() {
        var curHeartbeat = heartbeatSubscriber.get();
        var now = Timer.getMonotonicTimestamp();

        if (curHeartbeat < 0) {

            return false;
        }

        if (curHeartbeat != prevHeartbeatValue) {

            prevHeartbeatChangeTime = now;
            prevHeartbeatValue = curHeartbeat;
        }

        return (now - prevHeartbeatChangeTime) < HEARTBEAT_DEBOUNCE_SEC;
    }

    public Optional<Matrix<N3, N3>> getCameraMatrix() {
        var cameraMatrix = cameraIntrinsicsSubscriber.get();
        if (cameraMatrix != null && cameraMatrix.length == 9) {
            return Optional.of(MatBuilder.fill(Nat.N3(), Nat.N3(), cameraMatrix));
        } else return Optional.empty();
    }

    public Optional<Matrix<N8, N1>> getDistCoeffs() {
        var distCoeffs = cameraDistortionSubscriber.get();
        if (distCoeffs != null && distCoeffs.length <= 8) {

            double[] data = new double[8];
            Arrays.fill(data, 0);
            System.arraycopy(distCoeffs, 0, data, 0, distCoeffs.length);

            return Optional.of(MatBuilder.fill(Nat.N8(), Nat.N1(), data));
        } else return Optional.empty();
    }

    public final NetworkTable getCameraTable() {
        return cameraTable;
    }

    void verifyVersion() {
        if (!VERSION_CHECK_ENABLED) return;

        if ((Timer.getMonotonicTimestamp() - lastVersionCheckTime) < VERSION_CHECK_INTERVAL) return;
        lastVersionCheckTime = Timer.getMonotonicTimestamp();

        if (!heartbeatSubscriber.exists()) {
            var cameraNames = getTablesThatLookLikePhotonCameras();
            if (cameraNames.isEmpty()) {
                DriverStationErrors.reportError(
                        "Could not find **any** PhotonVision coprocessors on NetworkTables. Double check that PhotonVision is running, and that your camera is connected!",
                        false);
            } else {
                DriverStationErrors.reportError(
                        "PhotonVision coprocessor at path "
                                + path
                                + " not found on NetworkTables. Double check that your camera names match!",
                        true);

                var cameraNameStr = new StringBuilder();
                for (var c : cameraNames) {
                    cameraNameStr.append(" ==> ");
                    cameraNameStr.append(c);
                    cameraNameStr.append("\n");
                }

                DriverStationErrors.reportError(
                        "Found the following PhotonVision cameras on NetworkTables:\n"
                                + cameraNameStr.toString(),
                        false);
            }
        }

        else if (!isConnected()) {
            DriverStationErrors.reportWarning(
                    "PhotonVision coprocessor at path " + path + " is not sending new data.", false);
        }

        String versionString = versionEntry.get("");

        String local_uuid = PhotonPipelineResult.photonStruct.getInterfaceUUID();
        String remote_uuid = resultSubscriber.getInterfaceUUID();

        if (remote_uuid == null || remote_uuid.isEmpty()) {

            DriverStationErrors.reportWarning(
                    "PhotonVision coprocessor at path "
                            + path
                            + " has not reported a message interface UUID - is your coprocessor's camera started?",
                    false);
        } else if (!local_uuid.equals(remote_uuid)) {

            String bfw = """

                    >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
                    >>> !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
                    >>>                                         \s
                    >>> You are running an incompatible version \s
                    >>> of PhotonVision on your coprocessor!    \s
                    >>>                                         \s
                    >>> This is neither tested nor supported.   \s
                    >>> You MUST update PhotonVision,           \s
                    >>> PhotonLib, or both.                     \s
                    >>>                                         \s
                    >>> Your code will now crash.               \s
                    >>> We hope your day gets better.           \s
                    >>>                                         \s
                    >>> !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
                    >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
                    """;

            DriverStationErrors.reportWarning(bfw, false);
            String versionMismatchMessage =
                    "Photon version "
                            + PhotonVersion.versionString
                            + " (message definition version "
                            + local_uuid
                            + ")"
                            + " does not match coprocessor version "
                            + versionString
                            + " (message definition version "
                            + remote_uuid
                            + ")"
                            + "!";
            DriverStationErrors.reportError(versionMismatchMessage, false);
            throw new UnsupportedOperationException(versionMismatchMessage);
        }
    }

    private List<String> getTablesThatLookLikePhotonCameras() {
        return rootPhotonTable.getSubTables().stream()
                .filter(
                        it -> {
                            return rootPhotonTable.getSubTable(it).getEntry("rawBytes").exists();
                        })
                .toList();
    }
}
