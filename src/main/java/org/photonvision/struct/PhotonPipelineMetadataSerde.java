package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;

public class PhotonPipelineMetadataSerde implements PacketSerde<PhotonPipelineMetadata> {

    @Override
    public final String getInterfaceUUID() { return "5231116d7f87ff560e6aa5263d0eee02"; }
    @Override
    public final String getSchema() { return "int64 sequenceID;int64 captureTimestampNanos;int64 publishTimestampNanos;int64 timeSinceLastPong;"; }
    @Override
    public final String getTypeName() { return "PhotonPipelineMetadata"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, PhotonPipelineMetadata value) {

        packet.encode(value.sequenceID);

        packet.encode(value.captureTimestampNanos);

        packet.encode(value.publishTimestampNanos);

        packet.encode(value.timeSinceLastPong);
    }

    @Override
    public PhotonPipelineMetadata unpack(Packet packet) {
        var ret = new PhotonPipelineMetadata();

        ret.sequenceID = packet.decodeLong();

        ret.captureTimestampNanos = packet.decodeLong();

        ret.publishTimestampNanos = packet.decodeLong();

        ret.timeSinceLastPong = packet.decodeLong();

        return ret;
    }

    @Override
    public PacketSerde<?>[] getNestedPhotonMessages() {
        return new PacketSerde<?>[] {

        };
    }

    @Override
    public Struct<?>[] getNestedWpilibMessages() {
        return new Struct<?>[] {

        };
    }
}
