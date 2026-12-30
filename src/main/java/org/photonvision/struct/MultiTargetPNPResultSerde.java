package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;

public class MultiTargetPNPResultSerde implements PacketSerde<MultiTargetPNPResult> {

    @Override
    public final String getInterfaceUUID() { return "541096947e9f3ca2d3f425ff7b04aa7b"; }
    @Override
    public final String getSchema() { return "PnpResult:ae4d655c0a3104d88df4f5db144c1e86 estimatedPose;int16 fiducialIDsUsed[?];"; }
    @Override
    public final String getTypeName() { return "MultiTargetPNPResult"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, MultiTargetPNPResult value) {

        PnpResult.photonStruct.pack(packet, value.estimatedPose);

        packet.encodeListImpl(value.fiducialIDsUsed,PacketUtils::packShort);
    }

    @Override
    public MultiTargetPNPResult unpack(Packet packet) {
        var ret = new MultiTargetPNPResult();

        ret.estimatedPose = PnpResult.photonStruct.unpack(packet);

        ret.fiducialIDsUsed = packet.decodeListImpl(PacketUtils::unpackShort);

        return ret;
    }

    @Override
    public PacketSerde<?>[] getNestedPhotonMessages() {
        return new PacketSerde<?>[] {
            PnpResult.photonStruct
        };
    }

    @Override
    public Struct<?>[] getNestedWpilibMessages() {
        return new Struct<?>[] {

        };
    }
}
