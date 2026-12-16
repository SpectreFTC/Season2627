package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.Closeable;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Lets a laptop on the robot's Wi-Fi open the Limelight's web page while the Limelight
 * is plugged into the Control Hub. Press INIT, then open http://192.168.43.1:5801
 *
 * Only works while this OpMode is on the Driver Station screen. Doesn't move anything.
 */

@TeleOp(name = "Limelight Web Page", group = "Test")
public class LimelightWebPage extends LinearOpMode {

    //the limelight's address on the hub's usb port (usb index 0, the default)
    private static final String LIMELIGHT = "172.29.0.1";
    //5800 is the video, 5801 is the page, the rest is what the page talks to
    private static final int FIRST_PORT = 5800;
    private static final int LAST_PORT = 5807;

    @Override
    public void runOpMode() {
        List<Forwarder> forwarders = new ArrayList<>();
        List<Integer> busy = new ArrayList<>();
        for (int port = FIRST_PORT; port <= LAST_PORT; port++) {
            try {
                forwarders.add(new Forwarder(port, LIMELIGHT, port));
            } catch (IOException e) {
                busy.add(port);
            }
        }

        try {
            while (!isStopRequested()) {
                telemetry.addData("Limelight", canReach(LIMELIGHT, 5801)
                        ? "found" : "NOT FOUND (check the cable and the green light)");
                telemetry.addLine("On the robot's Wi-Fi, open http://192.168.43.1:5801");
                if (!busy.isEmpty()) {
                    telemetry.addData("Ports already in use", busy);
                }
                telemetry.update();
                sleep(1000);
            }
        } finally {
            for (Forwarder f : forwarders) f.close();
        }
    }

    static boolean canReach(String host, int port) {
        try (Socket s = new Socket()) {
            s.connect(new InetSocketAddress(host, port), 500);
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    /** Passes everything that arrives on one port to the same port on the Limelight, and back. */
    static class Forwarder implements Closeable {
        private final String host;
        private final int port;
        private final ServerSocket server;
        private final Set<Socket> sockets = ConcurrentHashMap.newKeySet();
        private volatile boolean closed = false;

        Forwarder(int listenPort, String host, int port) throws IOException {
            this.host = host;
            this.port = port;
            server = new ServerSocket();
            try {
                server.setReuseAddress(true);
                server.bind(new InetSocketAddress(listenPort));
            } catch (IOException e) {
                server.close();
                throw e;
            }
            run(this::acceptLoop);
        }

        private void acceptLoop() {
            while (!closed) {
                try {
                    Socket laptop = server.accept();
                    run(() -> connect(laptop));
                } catch (IOException e) {
                    if (server.isClosed()) return;
                }
            }
        }

        private void connect(Socket laptop) {
            Socket limelight = new Socket();
            sockets.add(laptop);
            sockets.add(limelight);
            try {
                if (closed) throw new IOException("closed");
                limelight.connect(new InetSocketAddress(host, port), 1000);
                laptop.setTcpNoDelay(true);
                limelight.setTcpNoDelay(true);
                run(() -> copy(limelight, laptop));
                copy(laptop, limelight);
            } catch (IOException e) {
                closeBoth(laptop, limelight);
            }
        }

        private void copy(Socket from, Socket to) {
            byte[] buffer = new byte[16384];
            try {
                InputStream in = from.getInputStream();
                OutputStream out = to.getOutputStream();
                int n;
                while ((n = in.read(buffer)) >= 0) {
                    out.write(buffer, 0, n);
                }
                //this side is done sending, the other side may still be answering
                to.shutdownOutput();
                if (from.isOutputShutdown()) closeBoth(from, to);
            } catch (IOException e) {
                closeBoth(from, to);
            }
        }

        private void closeBoth(Socket a, Socket b) {
            for (Socket s : new Socket[]{a, b}) {
                sockets.remove(s);
                try {
                    s.close();
                } catch (IOException ignored) {
                }
            }
        }

        private static void run(Runnable r) {
            Thread t = new Thread(r, "LimelightWebPage");
            t.setDaemon(true);
            t.start();
        }

        @Override
        public void close() {
            closed = true;
            try {
                server.close();
            } catch (IOException ignored) {
            }
            for (Socket s : sockets) closeBoth(s, s);
        }
    }
}