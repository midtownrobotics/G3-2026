package frc.lib.vision;

import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.SocketException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.function.LongSupplier;

public final class PhotonTimeSync implements AutoCloseable {
  private final DatagramSocket socket;
  private final LongSupplier clock;
  private final Thread worker;

  public PhotonTimeSync(int port, LongSupplier clock) throws SocketException {
    socket = new DatagramSocket(port);
    this.clock = clock;
    worker = Thread.ofPlatform().daemon().name("PhotonVision-TimeSync").unstarted(this::serve);
    worker.start();
  }

  public int port() { return socket.getLocalPort(); }

  public static byte[] response(byte[] request, int length, long now) {
    if (length != 10 || request.length < length || request[0] != 1 || request[1] != 1) {
      return null;
    }
    byte[] response = new byte[18];
    System.arraycopy(request, 0, response, 0, 10);
    response[1] = 2;
    ByteBuffer.wrap(response).order(ByteOrder.LITTLE_ENDIAN).putLong(10, now);
    return response;
  }

  private void serve() {
    byte[] buffer = new byte[64];
    while (!socket.isClosed()) {
      DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
      try {
        socket.receive(packet);
        byte[] reply = response(packet.getData(), packet.getLength(), clock.getAsLong());
        if (reply != null) {
          socket.send(new DatagramPacket(reply, reply.length, packet.getSocketAddress()));
        }
      } catch (IOException exception) {
        if (!socket.isClosed()) {
          org.wpilib.driverstation.DriverStationErrors.reportError(exception.getMessage(), false);
        }
      }
    }
  }

  @Override
  public void close() { socket.close(); }
}
