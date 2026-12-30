package org.photonvision.targeting;

import java.util.List;
import org.photonvision.common.dataflow.structures.PacketSerde;
import org.photonvision.struct.PhotonTrackedTargetSerde;
import org.photonvision.targeting.proto.PhotonTrackedTargetProto;
import org.photonvision.targeting.serde.PhotonStructSerializable;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.util.protobuf.ProtobufSerializable;

public class PhotonTrackedTarget
        implements ProtobufSerializable, PhotonStructSerializable<PhotonTrackedTarget> {
    private static final int MAX_CORNERS = 8;

    public double yaw;

    public double pitch;

    public double area;

    public double skew;

    public int fiducialId;

    public int objDetectId;

    public float objDetectConf;

    public Transform3d bestCameraToTarget;

    public Transform3d altCameraToTarget;

    public double poseAmbiguity;

    public List<TargetCorner> minAreaRectCorners;

    public List<TargetCorner> detectedCorners;

    public PhotonTrackedTarget(
            double yaw,
            double pitch,
            double area,
            double skew,
            int fiducialId,
            int classId,
            float objDetectConf,
            Transform3d pose,
            Transform3d altPose,
            double ambiguity,
            List<TargetCorner> minAreaRectCorners,
            List<TargetCorner> detectedCorners) {
        assert minAreaRectCorners.size() == 4;

        if (detectedCorners.size() > MAX_CORNERS) {
            detectedCorners = detectedCorners.subList(0, MAX_CORNERS);
        }

        this.yaw = yaw;
        this.pitch = pitch;
        this.area = area;
        this.skew = skew;
        this.fiducialId = fiducialId;
        this.objDetectId = classId;
        this.objDetectConf = objDetectConf;
        this.bestCameraToTarget = pose;
        this.altCameraToTarget = altPose;
        this.minAreaRectCorners = minAreaRectCorners;
        this.detectedCorners = detectedCorners;
        this.poseAmbiguity = ambiguity;
    }

    public PhotonTrackedTarget() {}

    public double getYaw() {
        return yaw;
    }

    public double getPitch() {
        return pitch;
    }

    public double getArea() {
        return area;
    }

    public double getSkew() {
        return skew;
    }

    public int getFiducialId() {
        return fiducialId;
    }

    public int getDetectedObjectClassID() {
        return objDetectId;
    }

    public float getDetectedObjectConfidence() {
        return objDetectConf;
    }

    public double getPoseAmbiguity() {
        return poseAmbiguity;
    }

    public List<TargetCorner> getMinAreaRectCorners() {
        return minAreaRectCorners;
    }

    public List<TargetCorner> getDetectedCorners() {
        return detectedCorners;
    }

    public Transform3d getBestCameraToTarget() {
        return bestCameraToTarget;
    }

    public Transform3d getAlternateCameraToTarget() {
        return altCameraToTarget;
    }

    @Override
    public int hashCode() {
        final int prime = 31;
        int result = 1;
        long temp;
        temp = Double.doubleToLongBits(yaw);
        result = prime * result + (int) (temp ^ (temp >>> 32));
        temp = Double.doubleToLongBits(pitch);
        result = prime * result + (int) (temp ^ (temp >>> 32));
        temp = Double.doubleToLongBits(area);
        result = prime * result + (int) (temp ^ (temp >>> 32));
        temp = Double.doubleToLongBits(skew);
        result = prime * result + (int) (temp ^ (temp >>> 32));
        result = prime * result + fiducialId;
        result = prime * result + objDetectId;
        result = prime * result + Float.floatToIntBits(objDetectConf);
        result = prime * result + ((bestCameraToTarget == null) ? 0 : bestCameraToTarget.hashCode());
        result = prime * result + ((altCameraToTarget == null) ? 0 : altCameraToTarget.hashCode());
        temp = Double.doubleToLongBits(poseAmbiguity);
        result = prime * result + (int) (temp ^ (temp >>> 32));
        result = prime * result + ((minAreaRectCorners == null) ? 0 : minAreaRectCorners.hashCode());
        result = prime * result + ((detectedCorners == null) ? 0 : detectedCorners.hashCode());
        return result;
    }

    @Override
    public boolean equals(Object obj) {
        if (this == obj) return true;
        if (obj == null) return false;
        if (getClass() != obj.getClass()) return false;
        PhotonTrackedTarget other = (PhotonTrackedTarget) obj;
        if (Double.doubleToLongBits(yaw) != Double.doubleToLongBits(other.yaw)) return false;
        if (Double.doubleToLongBits(pitch) != Double.doubleToLongBits(other.pitch)) return false;
        if (Double.doubleToLongBits(area) != Double.doubleToLongBits(other.area)) return false;
        if (Double.doubleToLongBits(skew) != Double.doubleToLongBits(other.skew)) return false;
        if (fiducialId != other.fiducialId) return false;
        if (objDetectId != other.objDetectId) return false;
        if (Float.floatToIntBits(objDetectConf) != Float.floatToIntBits(other.objDetectConf))
            return false;
        if (bestCameraToTarget == null) {
            if (other.bestCameraToTarget != null) return false;
        } else if (!bestCameraToTarget.equals(other.bestCameraToTarget)) return false;
        if (altCameraToTarget == null) {
            if (other.altCameraToTarget != null) return false;
        } else if (!altCameraToTarget.equals(other.altCameraToTarget)) return false;
        if (Double.doubleToLongBits(poseAmbiguity) != Double.doubleToLongBits(other.poseAmbiguity))
            return false;
        if (minAreaRectCorners == null) {
            if (other.minAreaRectCorners != null) return false;
        } else if (!minAreaRectCorners.equals(other.minAreaRectCorners)) return false;
        if (detectedCorners == null) {
            if (other.detectedCorners != null) return false;
        } else if (!detectedCorners.equals(other.detectedCorners)) return false;
        return true;
    }

    @Override
    public String toString() {
        return "PhotonTrackedTarget [yaw="
                + yaw
                + ", pitch="
                + pitch
                + ", area="
                + area
                + ", skew="
                + skew
                + ", fiducialId="
                + fiducialId
                + ", objDetectId="
                + objDetectId
                + ", objDetectConf="
                + objDetectConf
                + ", bestCameraToTarget="
                + bestCameraToTarget
                + ", altCameraToTarget="
                + altCameraToTarget
                + ", poseAmbiguity="
                + poseAmbiguity
                + ", minAreaRectCorners="
                + minAreaRectCorners
                + ", detectedCorners="
                + detectedCorners
                + "]";
    }

    public static final PhotonTrackedTargetProto proto = new PhotonTrackedTargetProto();

    public static final PhotonTrackedTargetSerde photonStruct = new PhotonTrackedTargetSerde();

    @Override
    public PacketSerde<PhotonTrackedTarget> getSerde() {
        return photonStruct;
    }
}
