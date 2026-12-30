package org.photonvision.common.networktables;

import io.avaje.json.JsonException;
import io.avaje.jsonb.Jsonb;
import java.util.HashSet;
import java.util.Set;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.wpilib.networktables.RawPublisher;

@SuppressWarnings("doclint")
public class PacketPublisher<T> implements AutoCloseable {
    public final RawPublisher publisher;
    private final PacketSerde<T> photonStruct;

    public PacketPublisher(RawPublisher publisher, PacketSerde<T> photonStruct) {
        this.publisher = publisher;
        this.photonStruct = photonStruct;

        try {
            this.publisher
                    .getTopic()
                    .setProperty("message_uuid", Jsonb.instance().toJson(photonStruct.getInterfaceUUID()));
        } catch (IllegalStateException | JsonException e) {

            e.printStackTrace();
            throw new RuntimeException(e);
        }
        addSchemaImpl(photonStruct, new HashSet<>());
    }

    public void set(T value, int byteSize) {
        var packet = new Packet(byteSize);
        photonStruct.pack(packet, value);
        publisher.set(packet.getWrittenDataCopy());
    }

    public void set(T value) {
        set(value, photonStruct.getMaxByteSize());
    }

    @Override
    public void close() {
        publisher.close();
    }

    private void addSchemaImpl(PacketSerde<?> struct, Set<String> seen) {
        var instance = this.publisher.getTopic().getInstance();

        String typeString = struct.getTypeString();

        if (instance.hasSchema(typeString)) {
            return;
        }

        if (!seen.add(typeString)) {
            throw new UnsupportedOperationException(typeString + ": circular reference with " + seen);
        }

        instance.addSchema(typeString, "photonstructschema", struct.getSchema());

        for (var inner : struct.getNestedPhotonMessages()) {
            addSchemaImpl(inner, seen);
        }
        for (var inner : struct.getNestedWpilibMessages()) {
            instance.addSchema(inner);
        }
        seen.remove(typeString);
    }
}
