package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import frc.lib.vision.FieldLayouts;
import frc.lib.vision.PhotonTimeSync;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

class VisionAndAssetsPortTest {
  @Test
  void allExistingAutonomousTrajectoriesLoad() throws Exception {
    PortRuntime.enabled();
    try (var paths = Files.list(Path.of("src/main/deploy/choreo"))) {
      for (Path path : paths.filter(p -> p.toString().endsWith(".traj")).toList()) {
        var trajectory = Choreo.<SwerveSample>loadTrajectory(path.getFileName().toString());
        assertTrue(trajectory.isPresent(), path.toString());
        assertFalse(trajectory.orElseThrow().samples().isEmpty(), path.toString());
        assertTrue(trajectory.orElseThrow().getInitialPose(false).isPresent());
      }
    }
  }

  @Test
  void calibrationWallRetainsItsOriginalCoordinates() throws Exception {
    var layout = FieldLayouts.loadLegacy(Path.of("src/main/deploy/apriltag/tagwall.json"));
    var tag = layout.getTagPose(1).orElseThrow();
    assertEquals(0.0, tag.getX(), 1e-12);
    assertEquals(1.9144, tag.getY(), 1e-12);
    assertEquals(1.2192, tag.getZ(), 1e-12);
  }

  @Test
  void cameraTimeSyncPreservesPacketAndNanosecondTime() throws Exception {
    byte[] request = ByteBuffer.allocate(10).order(ByteOrder.LITTLE_ENDIAN)
        .put((byte) 1).put((byte) 1).putLong(1234).array();
    long now = 9_876_543_210L;
    try (PhotonTimeSync server = new PhotonTimeSync(0, () -> now);
        DatagramSocket client = new DatagramSocket()) {
      client.setSoTimeout(2000);
      client.send(new DatagramPacket(request, request.length, InetAddress.getLoopbackAddress(), server.port()));
      DatagramPacket reply = new DatagramPacket(new byte[32], 32);
      client.receive(reply);
      ByteBuffer data = ByteBuffer.wrap(reply.getData()).order(ByteOrder.LITTLE_ENDIAN);
      assertEquals(18, reply.getLength());
      assertEquals(1, data.get(0));
      assertEquals(2, data.get(1));
      assertEquals(1234, data.getLong(2));
      assertEquals(now, data.getLong(10));
    }
    assertNull(PhotonTimeSync.response(new byte[10], 10, now));
    assertNull(PhotonTimeSync.response(request, 9, now));
  }
}
