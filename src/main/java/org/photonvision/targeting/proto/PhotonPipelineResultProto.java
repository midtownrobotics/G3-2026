package org.photonvision.targeting.proto;

import java.util.Optional;
import org.photonvision.proto.Photon.ProtobufPhotonPipelineResult;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.util.protobuf.Protobuf;
import us.hebi.quickbuf.Descriptors.Descriptor;

public class PhotonPipelineResultProto
        implements Protobuf<PhotonPipelineResult, ProtobufPhotonPipelineResult> {
    @Override
    public Class<PhotonPipelineResult> getTypeClass() {
        return PhotonPipelineResult.class;
    }

    @Override
    public Descriptor getDescriptor() {
        return ProtobufPhotonPipelineResult.getDescriptor();
    }

    @Override
    public ProtobufPhotonPipelineResult createMessage() {
        return ProtobufPhotonPipelineResult.newInstance();
    }

    @Override
    public PhotonPipelineResult unpack(ProtobufPhotonPipelineResult msg) {
        return new PhotonPipelineResult(
                msg.getSequenceId(),
                msg.getCaptureTimestampNanos(),
                msg.getNtPublishTimestampNanos(),
                msg.getTimeSinceLastPongNanos(),
                PhotonTrackedTarget.proto.unpack(msg.getTargets()),
                msg.hasMultiTargetResult()
                        ? Optional.of(MultiTargetPNPResult.proto.unpack(msg.getMultiTargetResult()))
                        : Optional.empty());
    }

    @Override
    public void pack(ProtobufPhotonPipelineResult msg, PhotonPipelineResult value) {
        PhotonTrackedTarget.proto.pack(msg.getMutableTargets(), value.getTargets());

        if (value.getMultiTagResult().isPresent()) {
            MultiTargetPNPResult.proto.pack(
                    msg.getMutableMultiTargetResult(), value.getMultiTagResult().get());
        } else {
            msg.clearMultiTargetResult();
        }

        msg.setSequenceId(value.metadata.getSequenceID());
        msg.setCaptureTimestampNanos(value.metadata.getCaptureTimestampNanos());
        msg.setNtPublishTimestampNanos(value.metadata.getPublishTimestampNanos());
        msg.setTimeSinceLastPongNanos(value.metadata.timeSinceLastPong);
    }
}
