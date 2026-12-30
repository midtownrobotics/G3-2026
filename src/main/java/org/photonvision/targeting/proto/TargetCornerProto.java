package org.photonvision.targeting.proto;

import java.util.ArrayList;
import java.util.List;
import org.photonvision.proto.Photon.ProtobufTargetCorner;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.util.protobuf.Protobuf;
import us.hebi.quickbuf.Descriptors.Descriptor;
import us.hebi.quickbuf.RepeatedMessage;

public class TargetCornerProto implements Protobuf<TargetCorner, ProtobufTargetCorner> {
    @Override
    public Class<TargetCorner> getTypeClass() {
        return TargetCorner.class;
    }

    @Override
    public Descriptor getDescriptor() {
        return ProtobufTargetCorner.getDescriptor();
    }

    @Override
    public ProtobufTargetCorner createMessage() {
        return ProtobufTargetCorner.newInstance();
    }

    @Override
    public TargetCorner unpack(ProtobufTargetCorner msg) {
        return new TargetCorner(msg.getX(), msg.getY());
    }

    public List<TargetCorner> unpack(RepeatedMessage<ProtobufTargetCorner> msg) {
        ArrayList<TargetCorner> corners = new ArrayList<>(msg.length());
        for (ProtobufTargetCorner corner : msg) {
            corners.add(unpack(corner));
        }
        return corners;
    }

    @Override
    public void pack(ProtobufTargetCorner msg, TargetCorner value) {
        msg.setX(value.x).setY(value.y);
    }

    public void pack(RepeatedMessage<ProtobufTargetCorner> msg, List<TargetCorner> value) {
        var corners = msg.reserve(value.size());
        for (TargetCorner targetCorner : value) {
            var corner = corners.next();
            pack(corner, targetCorner);
        }
    }
}
