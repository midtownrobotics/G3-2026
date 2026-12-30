package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;

public class TargetCornerSerde implements PacketSerde<TargetCorner> {

    @Override
    public final String getInterfaceUUID() { return "16f6ac0dedc8eaccb951f4895d9e18b6"; }
    @Override
    public final String getSchema() { return "float64 x;float64 y;"; }
    @Override
    public final String getTypeName() { return "TargetCorner"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, TargetCorner value) {

        packet.encode(value.x);

        packet.encode(value.y);
    }

    @Override
    public TargetCorner unpack(Packet packet) {
        var ret = new TargetCorner();

        ret.x = packet.decodeDouble();

        ret.y = packet.decodeDouble();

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
