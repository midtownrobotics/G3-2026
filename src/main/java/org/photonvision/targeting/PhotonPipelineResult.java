package org.photonvision.targeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.struct.PhotonPipelineResultSerde;
import org.photonvision.targeting.proto.PhotonPipelineResultProto;
import org.photonvision.targeting.serde.PhotonStructSerializable;
import org.wpilib.util.protobuf.ProtobufSerializable;

public class PhotonPipelineResult
        implements ProtobufSerializable, PhotonStructSerializable<PhotonPipelineResult> {
    private static boolean HAS_WARNED = false;

    public PhotonPipelineMetadata metadata;

    public List<PhotonTrackedTarget> targets = new ArrayList<>();

    public Optional<MultiTargetPNPResult> multitagResult;

    public PhotonPipelineResult() {
        this(new PhotonPipelineMetadata(), List.of(), Optional.empty());
    }

    public PhotonPipelineResult(
            long sequenceID,
            long captureTimestampNanos,
            long publishTimestampNanos,
            long timeSinceLastPong,
            List<PhotonTrackedTarget> targets) {
        this(
                new PhotonPipelineMetadata(
                        captureTimestampNanos, publishTimestampNanos, sequenceID, timeSinceLastPong),
                targets,
                Optional.empty());
    }

    public PhotonPipelineResult(
            long sequenceID,
            long captureTimestamp,
            long publishTimestamp,
            long timeSinceLastPong,
            List<PhotonTrackedTarget> targets,
            Optional<MultiTargetPNPResult> result) {
        this(
                new PhotonPipelineMetadata(
                        captureTimestamp, publishTimestamp, sequenceID, timeSinceLastPong),
                targets,
                result);
    }

    public PhotonPipelineResult(
            PhotonPipelineMetadata metadata,
            List<PhotonTrackedTarget> targets,
            Optional<MultiTargetPNPResult> result) {
        this.metadata = metadata;
        this.targets.addAll(targets);
        this.multitagResult = result;
    }

    public int getPacketSize() {
        throw new RuntimeException("TODO");

    }

    public PhotonTrackedTarget getBestTarget() {
        if (!hasTargets() && !HAS_WARNED) {
            String errStr =
                    "This PhotonPipelineResult object has no targets associated with it! Please check hasTargets() "
                            + "before calling this method. For more information, please review the PhotonLib "
                            + "documentation at https://docs.photonvision.org";
            System.err.println(errStr);
            new Exception().printStackTrace();
            HAS_WARNED = true;
        }
        return hasTargets() ? targets.get(0) : null;
    }

    public boolean hasTargets() {
        return !targets.isEmpty();
    }

    public List<PhotonTrackedTarget> getTargets() {
        return new ArrayList<>(targets);
    }

    public Optional<MultiTargetPNPResult> getMultiTagResult() {
        return multitagResult;
    }

    public double getTimestampSeconds() {
        return metadata.captureTimestampNanos / 1e9;
    }

    @Override
    public String toString() {
        return "PhotonPipelineResult [metadata="
                + metadata
                + ", targets="
                + targets
                + ", multitagResult="
                + multitagResult
                + "]";
    }

    @Override
    public int hashCode() {
        final int prime = 31;
        int result = 1;
        result = prime * result + ((metadata == null) ? 0 : metadata.hashCode());
        result = prime * result + ((targets == null) ? 0 : targets.hashCode());
        result = prime * result + ((multitagResult == null) ? 0 : multitagResult.hashCode());
        return result;
    }

    @Override
    public boolean equals(Object obj) {
        if (this == obj) return true;
        if (obj == null) return false;
        if (getClass() != obj.getClass()) return false;
        PhotonPipelineResult other = (PhotonPipelineResult) obj;
        if (metadata == null) {
            if (other.metadata != null) return false;
        } else if (!metadata.equals(other.metadata)) return false;
        if (targets == null) {
            if (other.targets != null) return false;
        } else if (!targets.equals(other.targets)) return false;
        if (multitagResult == null) {
            if (other.multitagResult != null) return false;
        } else if (!multitagResult.equals(other.multitagResult)) return false;
        return true;
    }

    public static final PhotonPipelineResultSerde photonStruct = new PhotonPipelineResultSerde();

    public static final PhotonPipelineResultProto proto = new PhotonPipelineResultProto();

    @Override
    public PacketSerde<PhotonPipelineResult> getSerde() {
        return photonStruct;
    }
}
