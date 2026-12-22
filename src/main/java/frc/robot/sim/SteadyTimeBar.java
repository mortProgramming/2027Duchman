package frc.robot.sim;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.Base64;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.wpilibj.simulation.SimHooks;

/**
 * Holds AdvantageScope's time bar still while the simulator's clock is stopped. Simulation only.
 *
 * <p>AdvantageScope asks for the time 4 times a second and assumes the clock runs in between, so
 * with a stopped clock the end of its time bar creeps forward and snaps back. This sits in front of
 * the NetworkTables server and, only while the clock is stopped, sends AdvantageScope a time that
 * can't creep (see {@link #sendStoppedTime}). Everything else is passed straight through.
 *
 * <p>Dashboards still connect to the usual port. Only programs on this laptop can.
 */
final class SteadyTimeBar {
  private static final String RTT_PROTOCOL = "rtt.networktables.first.wpi.edu";
  private static final long REPEAT_MILLIS = 10;
  /** AdvantageScope needs the normal time first, to set up its bar. */
  private static final long NORMAL_FIRST_NANOS = 3_000_000_000L;
  /** The stopped time is rounded up to a multiple of this: about half a second, in microseconds. */
  private static final long STOPPED_STEP = 1L << 19;

  private final int publicPort;
  private final int serverPort;

  SteadyTimeBar() {
    this(NetworkTableInstance.kDefaultPort4, NetworkTableInstance.kDefaultPort4 + 10);
  }

  SteadyTimeBar(int publicPort, int serverPort) {
    this.publicPort = publicPort;
    this.serverPort = serverPort;
  }

  void start() {
    daemon("SteadyTimeBar", this::run);
  }

  private void run() throws IOException, InterruptedException {
    // Move the real server over, then take its old port.
    startServer(serverPort);
    ServerSocket listener = null;
    for (int tries = 0; listener == null; tries++) {
      try {
        listener = new ServerSocket();
        listener.bind(new InetSocketAddress(InetAddress.getByName("127.0.0.1"), publicPort));
      } catch (IOException e) {
        listener.close();
        listener = null;
        if (tries == 30) {
          System.out.println("SteadyTimeBar is off (" + e.getMessage() + "); the time bar will wobble.");
          startServer(publicPort);
          return;
        }
        Thread.sleep(100);
      }
    }
    while (true) {
      Socket client = listener.accept();
      daemon("SteadyTimeBar client", () -> serve(client));
    }
  }

  private static void startServer(int port) {
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    nt.stopServer();
    nt.startServer("networktables.json", "", NetworkTableInstance.kDefaultPort3, port);
  }

  private void serve(Socket client) throws IOException {
    try (client) {
      client.setTcpNoDelay(true);
      InputStream in = client.getInputStream();
      StringBuilder header = new StringBuilder();
      while (header.indexOf("\r\n\r\n") < 0) {
        int b = in.read();
        if (b < 0 || header.length() > 16384) {
          return;
        }
        header.append((char) b);
      }
      if (header.indexOf(RTT_PROTOCOL) >= 0 && header.indexOf("/nt/AdvantageScope") >= 0) {
        answerTime(client, header.toString());
        return;
      }
      try (Socket server = new Socket(InetAddress.getByName("127.0.0.1"), serverPort)) {
        server.setTcpNoDelay(true);
        server.getOutputStream().write(header.toString().getBytes(StandardCharsets.ISO_8859_1));
        daemon("SteadyTimeBar replies", () -> copy(server, client));
        copy(client, server);
      }
    }
  }

  /** Passes bytes along until either side closes, then closes both. */
  private static void copy(Socket from, Socket to) throws IOException {
    try (from; to) {
      from.getInputStream().transferTo(to.getOutputStream());
    }
  }

  /** NetworkTables' clock-sync connection: the client sends its time, we answer with ours. */
  private static void answerTime(Socket client, String header) throws IOException {
    String key = null;
    for (String line : header.split("\r\n")) {
      if (line.regionMatches(true, 0, "Sec-WebSocket-Key:", 0, 18)) {
        key = line.substring(18).trim();
      }
    }
    if (key == null) {
      return;
    }
    OutputStream out = client.getOutputStream();
    out.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
            + "Sec-WebSocket-Accept: " + accept(key) + "\r\n"
            + "Sec-WebSocket-Protocol: " + RTT_PROTOCOL + "\r\n\r\n")
        .getBytes(StandardCharsets.ISO_8859_1));

    // The client's last message: its clock value, and when it got here. {0, 0} until the first one.
    long[] last = new long[2];
    long start = System.nanoTime();
    daemon("SteadyTimeBar repeat", () -> {
      boolean wasStopped = false;
      while (!client.isClosed()) {
        Thread.sleep(REPEAT_MILLIS);
        synchronized (last) {
          boolean stopped = isStopped(start);
          if (last[1] != 0 && (stopped || wasStopped)) { // Once more after it restarts.
            long clientNow = last[0] + (System.nanoTime() - last[1]) / 1000;
            if (stopped) {
              sendStoppedTime(out, clientNow);
            } else {
              sendTime(out, clientNow);
            }
          }
          wasStopped = stopped;
        }
      }
    });

    DataInputStream in = new DataInputStream(client.getInputStream());
    while (true) {
      int opcode = in.readUnsignedByte() & 0x0F;
      int length = in.readUnsignedByte() & 0x7F; // always masked, from a client
      if (length == 126) {
        length = in.readUnsignedShort();
      } else if (length == 127) {
        return; // nothing on this connection is that big
      }
      byte[] mask = in.readNBytes(4);
      byte[] data = in.readNBytes(length);
      for (int i = 0; i < data.length; i++) {
        data[i] ^= mask[i % 4];
      }
      if (opcode == 8) {
        return;
      }
      synchronized (last) {
        if (opcode == 9) {
          sendFrame(out, 10, data);
        } else if (opcode == 2) {
          last[0] = clientTime(data);
          last[1] = System.nanoTime();
          if (!isStopped(start)) {
            sendTime(out, last[0]);
          }
        }
      }
    }
  }

  /** The time out of a MessagePack [-1, 0, type, time] message. */
  private static long clientTime(byte[] message) throws IOException {
    ByteBuffer b = ByteBuffer.wrap(message, 4, message.length - 4);
    int kind = b.get() & 0xFF;
    return switch (kind) {
      case 0xCF, 0xD3 -> b.getLong();
      case 0xCB -> (long) b.getDouble();
      case 0xCE -> b.getInt() & 0xFFFFFFFFL;
      case 0xD2 -> b.getInt();
      default -> {
        if (kind < 0x80) {
          yield kind;
        }
        throw new IOException("Unexpected time message");
      }
    };
  }

  private static boolean isStopped(long start) {
    return SimHooks.isTimingPaused() && System.nanoTime() - start > NORMAL_FIRST_NANOS;
  }

  /**
   * AdvantageScope shows our time plus however long ago it heard from us. The client time sent here
   * is so big that adding a few milliseconds to it rounds away to nothing, so the bar can't move.
   * There are two sizes to pick from, so its clock is never near the point where rounding flips.
   */
  private static void sendStoppedTime(OutputStream out, long clientNow) throws IOException {
    long phase = clientNow % STOPPED_STEP;
    boolean nearFlip = phase >= STOPPED_STEP / 4 && phase < STOPPED_STEP / 2;
    double step = nearFlip ? STOPPED_STEP / 2 : STOPPED_STEP;
    long time = ((NetworkTablesJNI.now() + STOPPED_STEP - 1) / STOPPED_STEP) * STOPPED_STEP;
    sendFrame(out, 2, ByteBuffer.allocate(21)
        .put((byte) 0x94).put((byte) 0xFF)
        .put((byte) 0xCF).putLong(time)
        .put((byte) 2)
        .put((byte) 0xCB).putDouble(1.5 * (1L << 53) * step)
        .array());
  }

  private static void sendTime(OutputStream out, long clientTime) throws IOException {
    sendFrame(out, 2, ByteBuffer.allocate(21)
        .put((byte) 0x94).put((byte) 0xFF)
        .put((byte) 0xCF).putLong(NetworkTablesJNI.now())
        .put((byte) 2)
        .put((byte) 0xD3).putLong(clientTime)
        .array());
  }

  private static void sendFrame(OutputStream out, int opcode, byte[] data) throws IOException {
    byte[] frame = new byte[data.length + 2]; // clients only send short pings here
    frame[0] = (byte) (0x80 | opcode);
    frame[1] = (byte) data.length;
    System.arraycopy(data, 0, frame, 2, data.length);
    out.write(frame);
  }

  private static String accept(String key) throws IOException {
    try {
      byte[] hash = MessageDigest.getInstance("SHA-1")
          .digest((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").getBytes(StandardCharsets.ISO_8859_1));
      return Base64.getEncoder().encodeToString(hash);
    } catch (java.security.NoSuchAlgorithmException e) {
      throw new IOException(e);
    }
  }

  private interface Task {
    void run() throws IOException, InterruptedException;
  }

  private static void daemon(String name, Task task) {
    Thread thread = new Thread(() -> {
      try {
        task.run();
      } catch (IOException e) {
        // The other program closed its connection. Normal.
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
      }
    }, name);
    thread.setDaemon(true);
    thread.start();
  }
}
