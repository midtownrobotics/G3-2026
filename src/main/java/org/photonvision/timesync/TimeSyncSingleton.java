package org.photonvision.timesync;

import frc.lib.vision.PhotonTimeSync;
import java.net.SocketException;
import org.wpilib.networktables.NetworkTablesJNI;

public final class TimeSyncSingleton {
  private static PhotonTimeSync instance;
  private TimeSyncSingleton() {}
  public static synchronized boolean load() {
    if (instance == null) {
      try {
        instance = new PhotonTimeSync(5810, NetworkTablesJNI::now);
      } catch (SocketException exception) {
        throw new IllegalStateException("Cannot start PhotonVision timestamp synchronization", exception);
      }
    }
    return true;
  }
}
