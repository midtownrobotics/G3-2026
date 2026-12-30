package org.photonvision.common.networktables;

import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.BooleanSubscriber;
import org.wpilib.networktables.BooleanTopic;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.IntegerTopic;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.ProtobufPublisher;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructPublisher;

@SuppressWarnings("doclint")
public class NTTopicSet {
    public NetworkTable subTable;

    public PacketPublisher<PhotonPipelineResult> resultPublisher;
    public ProtobufPublisher<PhotonPipelineResult> protoResultPublisher;

    public IntegerPublisher pipelineIndexPublisher;
    public IntegerSubscriber pipelineIndexRequestSub;

    public BooleanTopic driverModeEntry;
    public BooleanPublisher driverModePublisher;
    public BooleanSubscriber driverModeSubscriber;

    public IntegerPublisher fpsLimitPublisher;
    public IntegerSubscriber fpsLimitSubscriber;

    public BooleanPublisher enabledPublisher;
    public BooleanSubscriber enabledSubscriber;

    public DoublePublisher latencyMillisEntry;
    public DoublePublisher fpsEntry;
    public BooleanPublisher hasTargetEntry;
    public DoublePublisher targetPitchEntry;
    public DoublePublisher targetYawEntry;
    public DoublePublisher targetAreaEntry;
    public StructPublisher<Transform3d> targetPoseEntry;
    public DoublePublisher targetSkewEntry;

    public DoublePublisher bestTargetPosX;
    public DoublePublisher bestTargetPosY;

    public IntegerTopic heartbeatTopic;
    public IntegerPublisher heartbeatPublisher;

    public DoubleArrayPublisher cameraIntrinsicsPublisher;
    public DoubleArrayPublisher cameraDistortionPublisher;

    public void updateEntries() {
        var rawBytesEntry =
                subTable
                        .getRawTopic("rawBytes")
                        .publish(
                                PhotonPipelineResult.photonStruct.getTypeString(),
                                PubSubOption.periodic(0.01),
                                PubSubOption.SEND_ALL,
                                PubSubOption.KEEP_DUPLICATES);

        resultPublisher =
                new PacketPublisher<PhotonPipelineResult>(rawBytesEntry, PhotonPipelineResult.photonStruct);
        protoResultPublisher =
                subTable
                        .getProtobufTopic("result_proto", PhotonPipelineResult.proto)
                        .publish(PubSubOption.periodic(0.01), PubSubOption.SEND_ALL);

        pipelineIndexPublisher = subTable.getIntegerTopic("pipelineIndexState").publish();
        pipelineIndexRequestSub = subTable.getIntegerTopic("pipelineIndexRequest").subscribe(0);

        driverModePublisher = subTable.getBooleanTopic("driverMode").publish();
        driverModeSubscriber = subTable.getBooleanTopic("driverModeRequest").subscribe(false);

        driverModeSubscriber.getTopic().publish().setDefault(false);

        fpsLimitPublisher = subTable.getIntegerTopic("fpsLimit").publish();
        fpsLimitSubscriber = subTable.getIntegerTopic("fpsLimitRequest").subscribe(-1);

        fpsLimitSubscriber.getTopic().publish().setDefault(-1);

        enabledPublisher = subTable.getBooleanTopic("enabled").publish();
        enabledSubscriber = subTable.getBooleanTopic("enabledRequest").subscribe(true);

        enabledSubscriber.getTopic().publish().setDefault(true);

        latencyMillisEntry = subTable.getDoubleTopic("latencyMillis").publish();
        fpsEntry = subTable.getDoubleTopic("fps").publish();
        hasTargetEntry = subTable.getBooleanTopic("hasTarget").publish();

        targetPitchEntry = subTable.getDoubleTopic("targetPitch").publish();
        targetAreaEntry = subTable.getDoubleTopic("targetArea").publish();
        targetYawEntry = subTable.getDoubleTopic("targetYaw").publish();
        targetPoseEntry = subTable.getStructTopic("targetPose", Transform3d.struct).publish();
        targetSkewEntry = subTable.getDoubleTopic("targetSkew").publish();

        bestTargetPosX = subTable.getDoubleTopic("targetPixelsX").publish();
        bestTargetPosY = subTable.getDoubleTopic("targetPixelsY").publish();

        heartbeatTopic = subTable.getIntegerTopic("heartbeat");
        heartbeatPublisher = heartbeatTopic.publish();

        cameraIntrinsicsPublisher = subTable.getDoubleArrayTopic("cameraIntrinsics").publish();
        cameraDistortionPublisher = subTable.getDoubleArrayTopic("cameraDistortion").publish();
    }

    @SuppressWarnings("DuplicatedCode")
    public void removeEntries() {
        if (resultPublisher != null) resultPublisher.close();
        if (pipelineIndexPublisher != null) pipelineIndexPublisher.close();
        if (pipelineIndexRequestSub != null) pipelineIndexRequestSub.close();

        if (driverModePublisher != null) driverModePublisher.close();
        if (driverModeSubscriber != null) driverModeSubscriber.close();

        if (fpsLimitPublisher != null) fpsLimitPublisher.close();
        if (fpsLimitSubscriber != null) fpsLimitSubscriber.close();

        if (enabledPublisher != null) enabledPublisher.close();
        if (enabledSubscriber != null) enabledSubscriber.close();

        if (latencyMillisEntry != null) latencyMillisEntry.close();
        if (fpsEntry != null) fpsEntry.close();
        if (hasTargetEntry != null) hasTargetEntry.close();
        if (targetPitchEntry != null) targetPitchEntry.close();
        if (targetAreaEntry != null) targetAreaEntry.close();
        if (targetYawEntry != null) targetYawEntry.close();
        if (targetPoseEntry != null) targetPoseEntry.close();
        if (targetSkewEntry != null) targetSkewEntry.close();
        if (bestTargetPosX != null) bestTargetPosX.close();
        if (bestTargetPosY != null) bestTargetPosY.close();

        if (heartbeatPublisher != null) heartbeatPublisher.close();

        if (cameraIntrinsicsPublisher != null) cameraIntrinsicsPublisher.close();
        if (cameraDistortionPublisher != null) cameraDistortionPublisher.close();
    }
}
