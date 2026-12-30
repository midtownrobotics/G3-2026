package org.photonvision.targeting;

import java.util.Objects;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.struct.TargetCornerSerde;
import org.photonvision.targeting.proto.TargetCornerProto;
import org.photonvision.targeting.serde.PhotonStructSerializable;
import org.wpilib.util.protobuf.ProtobufSerializable;

@SuppressWarnings("doclint")
public class TargetCorner implements ProtobufSerializable, PhotonStructSerializable<TargetCorner> {
    public double x;
    public double y;

    public TargetCorner(double cx, double cy) {
        this.x = cx;
        this.y = cy;
    }

    public TargetCorner() {
        this(0, 0);
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (o == null || getClass() != o.getClass()) return false;
        TargetCorner that = (TargetCorner) o;
        return Double.compare(that.x, x) == 0 && Double.compare(that.y, y) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(x, y);
    }

    @Override
    public String toString() {
        return "(" + x + "," + y + ')';
    }

    public static final TargetCornerProto proto = new TargetCornerProto();

    public static final TargetCornerSerde photonStruct = new TargetCornerSerde();

    @Override
    public PacketSerde<TargetCorner> getSerde() {
        return photonStruct;
    }
}
