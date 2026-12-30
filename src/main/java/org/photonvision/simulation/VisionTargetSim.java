package org.photonvision.simulation;

import java.util.List;
import org.photonvision.estimation.TargetModel;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;

public class VisionTargetSim {
    private Pose3d pose;
    private TargetModel model;

    public final int fiducialID;

    public final int objDetClassId;

    public final float objDetConf;

    public VisionTargetSim(Pose3d pose, TargetModel model) {
        this(pose, model, -1, -1, -1);
    }

    public VisionTargetSim(Pose3d pose, TargetModel model, int id) {
        this(pose, model, id, -1, -1);
    }

    public VisionTargetSim(Pose3d pose, TargetModel model, int objDetClassId, float objDetConf) {
        this(pose, model, -1, objDetClassId, objDetConf);
    }

    private VisionTargetSim(
            Pose3d pose, TargetModel model, int id, int objDetClassId, float objDetConf) {
        this.pose = pose;
        this.model = model;
        this.fiducialID = id;
        this.objDetClassId = objDetClassId;
        this.objDetConf = objDetConf;
    }

    public void setPose(Pose3d pose) {
        this.pose = pose;
    }

    public void setModel(TargetModel model) {
        this.model = model;
    }

    public Pose3d getPose() {
        return pose;
    }

    public TargetModel getModel() {
        return model;
    }

    public List<Translation3d> getFieldVertices() {
        return model.getFieldVertices(pose);
    }

    @Override
    public boolean equals(Object obj) {
        return this == obj
                && obj instanceof VisionTargetSim o
                && pose.equals(o.pose)
                && model.equals(o.model);
    }
}
