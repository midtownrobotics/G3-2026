package org.photonvision.common.hardware;

@SuppressWarnings("doclint")
public enum VisionLEDMode {
    kDefault(-1),
    kOff(0),
    kOn(1),
    kBlink(2);

    public final int value;

    VisionLEDMode(int value) {
        this.value = value;
    }

    @Override
    public String toString() {
        return switch (this) {
            case kDefault -> "Default";
            case kOff -> "Off";
            case kOn -> "On";
            case kBlink -> "Blink";
        };
    }
}
