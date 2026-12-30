package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;

public class PhotonPipelineResultSerde implements PacketSerde<PhotonPipelineResult> {

    @Override
    public final String getInterfaceUUID() { return "fd353b11f3a818e9c5b457c7dc5a8f5c"; }
    @Override
    public final String getSchema() { return "PhotonPipelineMetadata:5231116d7f87ff560e6aa5263d0eee02 metadata;PhotonTrackedTarget:cc6dbb5c5c1e0fa808108019b20863f1 targets[?];optional MultiTargetPNPResult:541096947e9f3ca2d3f425ff7b04aa7b multitagResult;"; }
    @Override
    public final String getTypeName() { return "PhotonPipelineResult"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, PhotonPipelineResult value) {

        PhotonPipelineMetadata.photonStruct.pack(packet, value.metadata);

        packet.encodeListImpl(value.targets,PhotonTrackedTarget.photonStruct::pack);

        packet.encodeOptionalImpl(value.multitagResult,MultiTargetPNPResult.photonStruct::pack);
    }

    @Override
    public PhotonPipelineResult unpack(Packet packet) {
        var ret = new PhotonPipelineResult();

        ret.metadata = PhotonPipelineMetadata.photonStruct.unpack(packet);

        ret.targets = packet.decodeListImpl(PhotonTrackedTarget.photonStruct::unpack);

        ret.multitagResult = packet.decodeOptionalImpl(MultiTargetPNPResult.photonStruct::unpack);

        return ret;
    }

    @Override
    public PacketSerde<?>[] getNestedPhotonMessages() {
        return new PacketSerde<?>[] {
            PhotonTrackedTarget.photonStruct,PhotonPipelineMetadata.photonStruct,MultiTargetPNPResult.photonStruct
        };
    }

    @Override
    public Struct<?>[] getNestedWpilibMessages() {
        return new Struct<?>[] {

        };
    }
}
