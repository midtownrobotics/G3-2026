package org.photonvision.common.networktables;

import java.util.ArrayList;
import java.util.List;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.wpilib.networktables.RawSubscriber;

@SuppressWarnings("doclint")
public class PacketSubscriber<T> implements AutoCloseable {
    public static class PacketResult<U> {
        public final U value;
        public final long timestamp;

        public PacketResult(U value, long timestamp) {
            this.value = value;
            this.timestamp = timestamp;
        }

        public PacketResult() {
            this(null, 0);
        }
    }

    public final RawSubscriber subscriber;
    private final PacketSerde<T> serde;

    private final Packet packet = new Packet(1);

    public PacketSubscriber(RawSubscriber subscriber, PacketSerde<T> serde) {
        this.subscriber = subscriber;
        this.serde = serde;
    }

    private PacketResult<T> parse(byte[] data, long timestamp) {
        packet.clear();
        packet.setData(data);
        if (packet.getSize() < 1) {
            return new PacketResult<T>();
        }

        return new PacketResult<>(serde.unpack(packet), timestamp);
    }

    public PacketResult<T> get() {

        var data = subscriber.getAtomic();

        if (data.timestamp == 0) {
            return new PacketResult<>();
        }

        return parse(data.value, data.timestamp);
    }

    @Override
    public void close() {
        subscriber.close();
    }

    public String getInterfaceUUID() {

        var uuidStr = subscriber.getTopic().getProperty("message_uuid");

        if (uuidStr.equals("null")) {
            return "";
        }

        return uuidStr.replace("\"", "");
    }

    public List<PacketResult<T>> getAllChanges() {

        var changes = subscriber.readQueue();

        List<PacketResult<T>> ret = new ArrayList<>(changes.length);
        for (var change : changes) {
            ret.add(parse(change.value, change.timestamp));
        }

        return ret;
    }
}
