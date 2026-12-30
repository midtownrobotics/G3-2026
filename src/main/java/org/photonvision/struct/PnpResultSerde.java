package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;
import org.wpilib.math.geometry.Transform3d;

public class PnpResultSerde implements PacketSerde<PnpResult> {

    @Override
    public final String getInterfaceUUID() { return "ae4d655c0a3104d88df4f5db144c1e86"; }
    @Override
    public final String getSchema() { return "Transform3d best;Transform3d alt;float64 bestReprojErr;float64 altReprojErr;float64 ambiguity;"; }
    @Override
    public final String getTypeName() { return "PnpResult"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, PnpResult value) {

        PacketUtils.packTransform3d(packet, value.best);

        PacketUtils.packTransform3d(packet, value.alt);

        packet.encode(value.bestReprojErr);

        packet.encode(value.altReprojErr);

        packet.encode(value.ambiguity);
    }

    @Override
    public PnpResult unpack(Packet packet) {
        var ret = new PnpResult();

        ret.best = PacketUtils.unpackTransform3d(packet);

        ret.alt = PacketUtils.unpackTransform3d(packet);

        ret.bestReprojErr = packet.decodeDouble();

        ret.altReprojErr = packet.decodeDouble();

        ret.ambiguity = packet.decodeDouble();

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
            Transform3d.struct
        };
    }
}
