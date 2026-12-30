package org.photonvision.struct;

import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.utils.PacketUtils;

import org.photonvision.targeting.*;

import java.util.function.BiConsumer;
import java.util.function.Function;

import org.wpilib.util.struct.Struct;
import org.wpilib.math.geometry.Transform3d;

public class PhotonTrackedTargetSerde implements PacketSerde<PhotonTrackedTarget> {

    @Override
    public final String getInterfaceUUID() { return "cc6dbb5c5c1e0fa808108019b20863f1"; }
    @Override
    public final String getSchema() { return "float64 yaw;float64 pitch;float64 area;float64 skew;int32 fiducialId;int32 objDetectId;float32 objDetectConf;Transform3d bestCameraToTarget;Transform3d altCameraToTarget;float64 poseAmbiguity;TargetCorner:16f6ac0dedc8eaccb951f4895d9e18b6 minAreaRectCorners[?];TargetCorner:16f6ac0dedc8eaccb951f4895d9e18b6 detectedCorners[?];"; }
    @Override
    public final String getTypeName() { return "PhotonTrackedTarget"; }

    @Override
    public int getMaxByteSize() {

        throw new UnsupportedOperationException("Unimplemented method 'getMaxByteSize'");
    }
    @Override
    public void pack(Packet packet, PhotonTrackedTarget value) {

        packet.encode(value.yaw);

        packet.encode(value.pitch);

        packet.encode(value.area);

        packet.encode(value.skew);

        packet.encode(value.fiducialId);

        packet.encode(value.objDetectId);

        packet.encode(value.objDetectConf);

        PacketUtils.packTransform3d(packet, value.bestCameraToTarget);

        PacketUtils.packTransform3d(packet, value.altCameraToTarget);

        packet.encode(value.poseAmbiguity);

        packet.encodeListImpl(value.minAreaRectCorners,TargetCorner.photonStruct::pack);

        packet.encodeListImpl(value.detectedCorners,TargetCorner.photonStruct::pack);
    }

    @Override
    public PhotonTrackedTarget unpack(Packet packet) {
        var ret = new PhotonTrackedTarget();

        ret.yaw = packet.decodeDouble();

        ret.pitch = packet.decodeDouble();

        ret.area = packet.decodeDouble();

        ret.skew = packet.decodeDouble();

        ret.fiducialId = packet.decodeInt();

        ret.objDetectId = packet.decodeInt();

        ret.objDetectConf = packet.decodeFloat();

        ret.bestCameraToTarget = PacketUtils.unpackTransform3d(packet);

        ret.altCameraToTarget = PacketUtils.unpackTransform3d(packet);

        ret.poseAmbiguity = packet.decodeDouble();

        ret.minAreaRectCorners = packet.decodeListImpl(TargetCorner.photonStruct::unpack);

        ret.detectedCorners = packet.decodeListImpl(TargetCorner.photonStruct::unpack);

        return ret;
    }

    @Override
    public PacketSerde<?>[] getNestedPhotonMessages() {
        return new PacketSerde<?>[] {
            TargetCorner.photonStruct
        };
    }

    @Override
    public Struct<?>[] getNestedWpilibMessages() {
        return new Struct<?>[] {
            Transform3d.struct
        };
    }
}
