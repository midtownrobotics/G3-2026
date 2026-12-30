package org.photonvision.common.dataflow.structures;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.BiConsumer;
import java.util.function.Function;
import org.photonvision.targeting.serde.PhotonStructSerializable;

@SuppressWarnings("doclint")
public class Packet {

    byte[] packetData;

    int readPos, writePos;

    public static final int MAX_ARRAY_LEN = Byte.MAX_VALUE;

    public Packet(int size) {
        packetData = new byte[size];
    }

    public Packet(byte[] data) {
        packetData = data;
    }

    public void clear() {
        packetData = new byte[packetData.length];
        readPos = 0;
        writePos = 0;
    }

    public int getNumBytesWritten() {
        return writePos + 1;
    }

    public int getNumBytesRead() {
        return readPos + 1;
    }

    public int getSize() {
        return packetData.length;
    }

    public byte[] getWrittenDataCopy() {
        return Arrays.copyOfRange(packetData, 0, writePos);
    }

    public void setData(byte[] data) {
        packetData = data;
    }

    public static final int SOFT_MAX_ARRAY_LENGTH = Integer.MAX_VALUE - 8;

    private static int newLength(int oldLength, int minGrowth, int prefGrowth) {

        int prefLength = oldLength + Math.max(minGrowth, prefGrowth);
        if (0 < prefLength && prefLength <= SOFT_MAX_ARRAY_LENGTH) {
            return prefLength;
        } else {

            return hugeLength(oldLength, minGrowth);
        }
    }

    private static int hugeLength(int oldLength, int minGrowth) {
        int minLength = oldLength + minGrowth;
        if (minLength < 0) {
            throw new OutOfMemoryError(
                    "Required array length " + oldLength + " + " + minGrowth + " is too large");
        } else if (minLength <= SOFT_MAX_ARRAY_LENGTH) {
            return SOFT_MAX_ARRAY_LENGTH;
        } else {
            return minLength;
        }
    }

    private void ensureCapacity(int bytesToAdd) {
        int minCapacity = writePos + bytesToAdd;
        int oldCapacity = packetData.length;
        if (minCapacity <= oldCapacity) {
            return;
        }
        if (oldCapacity > 0) {
            int newCapacity =
                    Packet.newLength(
                            oldCapacity,
                            minCapacity - oldCapacity,
                            oldCapacity >> 1  );
            packetData = Arrays.copyOf(packetData, newCapacity);
        } else {
            packetData = new byte[Math.max(256, minCapacity)];
        }
    }

    public void encode(byte src) {
        ensureCapacity(1);
        packetData[writePos++] = src;
    }

    public void encode(short src) {
        ensureCapacity(2);
        packetData[writePos++] = (byte) src;
        packetData[writePos++] = (byte) (src >>> 8);
    }

    public void encode(int src) {
        ensureCapacity(4);
        packetData[writePos++] = (byte) src;
        packetData[writePos++] = (byte) (src >>> 8);
        packetData[writePos++] = (byte) (src >>> 16);
        packetData[writePos++] = (byte) (src >>> 24);
    }

    public void encode(float src) {
        ensureCapacity(4);
        int data = Float.floatToIntBits(src);
        packetData[writePos++] = (byte) (data & 0xff);
        packetData[writePos++] = (byte) ((data >> 8) & 0xff);
        packetData[writePos++] = (byte) ((data >> 16) & 0xff);
        packetData[writePos++] = (byte) ((data >> 24) & 0xff);
    }

    public void encode(long src) {
        ensureCapacity(8);
        packetData[writePos++] = (byte) src;
        packetData[writePos++] = (byte) ((src >> 8) & 0xff);
        packetData[writePos++] = (byte) ((src >> 16) & 0xff);
        packetData[writePos++] = (byte) ((src >> 24) & 0xff);
        packetData[writePos++] = (byte) ((src >> 32) & 0xff);
        packetData[writePos++] = (byte) ((src >> 40) & 0xff);
        packetData[writePos++] = (byte) ((src >> 48) & 0xff);
        packetData[writePos++] = (byte) ((src >> 56) & 0xff);
    }

    public void encode(double src) {
        ensureCapacity(8);
        long data = Double.doubleToRawLongBits(src);
        packetData[writePos++] = (byte) (data & 0xff);
        packetData[writePos++] = (byte) ((data >> 8) & 0xff);
        packetData[writePos++] = (byte) ((data >> 16) & 0xff);
        packetData[writePos++] = (byte) ((data >> 24) & 0xff);
        packetData[writePos++] = (byte) ((data >> 32) & 0xff);
        packetData[writePos++] = (byte) ((data >> 40) & 0xff);
        packetData[writePos++] = (byte) ((data >> 48) & 0xff);
        packetData[writePos++] = (byte) ((data >> 56) & 0xff);
    }

    public void encode(boolean src) {
        ensureCapacity(1);
        packetData[writePos++] = src ? (byte) 1 : (byte) 0;
    }

    public <T extends PhotonStructSerializable<T>> void encode(T data) {
        data.getSerde().pack(this, data);
    }

    public <T> void encodeListImpl(List<T> data, BiConsumer<Packet, T> encoder) {
        byte size = (byte) data.size();
        if (data.size() > Byte.MAX_VALUE) {
            throw new RuntimeException("Array too long! Got " + size);
        }

        encode(size);

        for (var f : data) {
            encoder.accept(this, f);
        }
    }

    public <T> void encodeOptionalImpl(Optional<T> data, BiConsumer<Packet, T> encoder) {
        encode(data.isPresent());
        if (data.isPresent()) {
            encoder.accept(this, data.get());
        }
    }

    public <T extends PhotonStructSerializable<T>> void encodeList(List<T> data) {

        BiConsumer<Packet, T> encoder;
        if (data.isEmpty()) {
            encoder =
                    (packet, value) -> {
                        ;
                    };
        } else {
            encoder = data.get(0).getSerde()::pack;
        }

        encodeListImpl(data, encoder);
    }

    public <T extends PhotonStructSerializable<T>> void encodeOptional(Optional<T> data) {

        BiConsumer<Packet, T> encoder;
        if (data.isPresent()) {
            encoder = data.get().getSerde()::pack;
        } else {
            encoder =
                    (packet, value) -> {
                        ;
                    };
        }

        encodeOptionalImpl(data, encoder);
    }

    public byte decodeByte() {
        if (packetData.length < readPos + 1) {
            return '\0';
        }
        return packetData[readPos++];
    }

    public short decodeShort() {
        if (packetData.length < readPos + 2) {
            return 0;
        }
        return (short) ((0xff & packetData[readPos++]) | (0xff & packetData[readPos++]) << 8);
    }

    public int decodeInt() {
        if (packetData.length < readPos + 4) {
            return 0;
        }
        return (0xff & packetData[readPos++])
                | (0xff & packetData[readPos++]) << 8
                | (0xff & packetData[readPos++]) << 16
                | (0xff & packetData[readPos++]) << 24;
    }

    public long decodeLong() {
        if (packetData.length < (readPos + 8)) {
            return 0;
        }
        long data =
                (long)
                        (0xff & packetData[readPos++]
                                | (long) (0xff & packetData[readPos++]) << 8
                                | (long) (0xff & packetData[readPos++]) << 16
                                | (long) (0xff & packetData[readPos++]) << 24
                                | (long) (0xff & packetData[readPos++]) << 32
                                | (long) (0xff & packetData[readPos++]) << 40
                                | (long) (0xff & packetData[readPos++]) << 48
                                | (long) (0xff & packetData[readPos++]) << 56);
        return data;
    }

    public float decodeFloat() {
        if (packetData.length < (readPos + 4)) {
            return 0;
        }

        int data =
                ((0xff & packetData[readPos++]
                        | (0xff & packetData[readPos++]) << 8
                        | (0xff & packetData[readPos++]) << 16
                        | (0xff & packetData[readPos++]) << 24));
        return Float.intBitsToFloat(data);
    }

    public double decodeDouble() {
        if (packetData.length < (readPos + 8)) {
            return 0;
        }
        long data =
                (long)
                        (0xff & packetData[readPos++]
                                | (long) (0xff & packetData[readPos++]) << 8
                                | (long) (0xff & packetData[readPos++]) << 16
                                | (long) (0xff & packetData[readPos++]) << 24
                                | (long) (0xff & packetData[readPos++]) << 32
                                | (long) (0xff & packetData[readPos++]) << 40
                                | (long) (0xff & packetData[readPos++]) << 48
                                | (long) (0xff & packetData[readPos++]) << 56);
        return Double.longBitsToDouble(data);
    }

    public boolean decodeBoolean() {
        if (packetData.length < readPos + 1) {
            return false;
        }
        return packetData[readPos++] == 1;
    }

    public <T extends PhotonStructSerializable<T>> T decode(PhotonStructSerializable<T> t) {
        return t.getSerde().unpack(this);
    }

    public <T> List<T> decodeListImpl(Function<Packet, T> decoder) {
        byte length = decodeByte();

        var ret = new ArrayList<T>();
        ret.ensureCapacity(length);

        for (int i = 0; i < length; i++) {
            ret.add(decoder.apply(this));
        }

        return ret;
    }

    public <T> Optional<T> decodeOptionalImpl(Function<Packet, T> decoder) {
        var present = decodeBoolean();
        if (present) {
            return Optional.of(decoder.apply(this));
        }
        return Optional.empty();
    }

    public <T extends PhotonStructSerializable<T>> List<T> decodeList(PacketSerde<T> serde) {
        return decodeListImpl(serde::unpack);
    }

    public <T extends PhotonStructSerializable<T>> Optional<T> decodeOptional(PacketSerde<T> serde) {
        return decodeOptionalImpl(serde::unpack);
    }
}
