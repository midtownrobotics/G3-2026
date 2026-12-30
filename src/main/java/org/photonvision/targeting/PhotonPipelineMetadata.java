package org.photonvision.targeting;

import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.struct.PhotonPipelineMetadataSerde;
import org.photonvision.targeting.serde.PhotonStructSerializable;

public class PhotonPipelineMetadata implements PhotonStructSerializable<PhotonPipelineMetadata> {

    public long captureTimestampNanos;
    public long publishTimestampNanos;

    public long sequenceID;

    public long timeSinceLastPong;

    public PhotonPipelineMetadata(
            long captureTimestampNanos,
            long publishTimestampNanos,
            long sequenceID,
            long timeSinceLastPong) {
        this.captureTimestampNanos = captureTimestampNanos;
        this.publishTimestampNanos = publishTimestampNanos;
        this.sequenceID = sequenceID;
        this.timeSinceLastPong = timeSinceLastPong;
    }

    public PhotonPipelineMetadata() {
        this(-1, -1, -1, Long.MAX_VALUE);
    }

    public double getLatencyMillis() {
        return (publishTimestampNanos - captureTimestampNanos) / 1e6;
    }

    public long getCaptureTimestampNanos() {
        return captureTimestampNanos;
    }

    public long getPublishTimestampNanos() {
        return publishTimestampNanos;
    }

    public long getSequenceID() {
        return sequenceID;
    }

    @Override
    public String toString() {
        return "PhotonPipelineMetadata [captureTimestampNanos="
                + captureTimestampNanos
                + ", publishTimestampNanos="
                + publishTimestampNanos
                + ", sequenceID="
                + sequenceID
                + ", timeSinceLastPong="
                + timeSinceLastPong
                + "]";
    }

    @Override
    public int hashCode() {
        final int prime = 31;
        int result = 1;
        result = prime * result + (int) (captureTimestampNanos ^ (captureTimestampNanos >>> 32));
        result = prime * result + (int) (publishTimestampNanos ^ (publishTimestampNanos >>> 32));
        result = prime * result + (int) (sequenceID ^ (sequenceID >>> 32));
        result = prime * result + (int) (timeSinceLastPong ^ (timeSinceLastPong >>> 32));
        return result;
    }

    @Override
    public boolean equals(Object obj) {
        if (this == obj) return true;
        if (obj == null) return false;
        if (getClass() != obj.getClass()) return false;
        PhotonPipelineMetadata other = (PhotonPipelineMetadata) obj;
        if (captureTimestampNanos != other.captureTimestampNanos) return false;
        if (publishTimestampNanos != other.publishTimestampNanos) return false;
        if (sequenceID != other.sequenceID) return false;
        if (timeSinceLastPong != other.timeSinceLastPong) return false;
        return true;
    }

    public static final PhotonPipelineMetadataSerde photonStruct = new PhotonPipelineMetadataSerde();

    @Override
    public PacketSerde<PhotonPipelineMetadata> getSerde() {
        return photonStruct;
    }
}
