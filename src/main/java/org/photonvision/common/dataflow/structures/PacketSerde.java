package org.photonvision.common.dataflow.structures;

import org.wpilib.util.struct.Struct;

@SuppressWarnings("doclint")
public interface PacketSerde<T> {
    int getMaxByteSize();

    void pack(Packet packet, T value);

    T unpack(Packet packet);

    String getTypeName();

    default String getTypeString() {
        return "photonstruct:" + getTypeName() + ":" + getInterfaceUUID();
    }

    default PacketSerde<?>[] getNestedPhotonMessages() {
        return new PacketSerde<?>[] {};
    }

    default Struct<?>[] getNestedWpilibMessages() {
        return new Struct<?>[] {};
    }

    String getSchema();

    String getInterfaceUUID();
}
