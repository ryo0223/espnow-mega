package com.espnow.livevideo;

import java.util.Arrays;

/** Wire framing for the ESP32-C6 USB viewer output: 24-byte V2 or legacy 16-byte V1 header + JPEG. */
public final class VideoProtocol {
    public static final int USB_VENDOR_ESPRESSIF = 0x303A;
    public static final int USB_PRODUCT_VIDEO = 0x1001;
    public static final int SYNC_MAGIC = 0xEDFE55AB;
    public static final int SYNC_MAGIC_V1 = 0xEDFE55AA;
    public static final int HEADER_SIZE = 24;
    public static final int HEADER_SIZE_V1 = 16;
    public static final int MAX_FRAME_BYTES = 64 * 1024;

    private VideoProtocol() {}

    public static final class Frame {
        public final long frameId;
        public final int frameLen;
        public final int rssi;
        public final int channel;
        public final int fpsX10;
        public final long txTsMs;
        public final int fecRecovered;
        public final int rxReasmMs;
        public final byte[] jpeg;

        public Frame(long frameId, int frameLen, int rssi, int channel, int fpsX10,
                     long txTsMs, int fecRecovered, int rxReasmMs, byte[] jpeg) {
            this.frameId = frameId;
            this.frameLen = frameLen;
            this.rssi = rssi;
            this.channel = channel;
            this.fpsX10 = fpsX10;
            this.txTsMs = txTsMs;
            this.fecRecovered = fecRecovered;
            this.rxReasmMs = rxReasmMs;
            this.jpeg = jpeg;
        }
    }

    public interface Sink {
        void onFrame(Frame frame);
    }

    public static final class FrameParser {
        private byte[] buf = new byte[8192];
        private int len;

        public void reset() {
            len = 0;
        }

        public void feed(byte[] data, int off, int count, Sink sink) {
            if (count <= 0) return;
            ensure(len + count);
            System.arraycopy(data, off, buf, len, count);
            len += count;
            parse(sink);
        }

        private void ensure(int needed) {
            if (needed <= buf.length) return;
            int cap = buf.length;
            while (cap < needed) cap *= 2;
            buf = Arrays.copyOf(buf, cap);
        }

        private void consume(int count) {
            if (count <= 0) return;
            if (count >= len) {
                len = 0;
                return;
            }
            System.arraycopy(buf, count, buf, 0, len - count);
            len -= count;
        }

        private int findSync(byte b0, byte b1, byte b2, byte b3) {
            for (int i = 0; i <= len - 4; i++) {
                if (buf[i] == b0 && buf[i + 1] == b1 && buf[i + 2] == b2 && buf[i + 3] == b3) {
                    return i;
                }
            }
            return -1;
        }

        private static long u32(byte[] b, int off) {
            return (b[off] & 0xFFL)
                    | ((b[off + 1] & 0xFFL) << 8)
                    | ((b[off + 2] & 0xFFL) << 16)
                    | ((b[off + 3] & 0xFFL) << 24);
        }

        private static int u16(byte[] b, int off) {
            return (b[off] & 0xFF) | ((b[off + 1] & 0xFF) << 8);
        }

        private void parse(Sink sink) {
            while (true) {
                int idx2 = findSync((byte) 0xAB, (byte) 0x55, (byte) 0xFE, (byte) 0xED);
                int idx1 = findSync((byte) 0xAA, (byte) 0x55, (byte) 0xFE, (byte) 0xED);
                if (idx2 < 0 && idx1 < 0) {
                    if (len > 3) consume(len - 3);
                    return;
                }
                boolean v2 = idx2 >= 0 && (idx1 < 0 || idx2 <= idx1);
                int idx = v2 ? idx2 : idx1;
                if (idx > 0) consume(idx);

                int hdrSize = v2 ? HEADER_SIZE : HEADER_SIZE_V1;
                if (len < hdrSize) return;

                long sync = u32(buf, 0);
                long expected = v2 ? (SYNC_MAGIC & 0xFFFFFFFFL) : (SYNC_MAGIC_V1 & 0xFFFFFFFFL);
                long frameLen = u32(buf, 8);
                if (sync != expected || frameLen <= 0 || frameLen > MAX_FRAME_BYTES) {
                    consume(1);
                    continue;
                }
                int total = hdrSize + (int) frameLen;
                if (len < total) return;
                if ((buf[hdrSize] & 0xFF) != 0xFF || (buf[hdrSize + 1] & 0xFF) != 0xD8) {
                    consume(1);
                    continue;
                }

                byte[] jpeg = Arrays.copyOfRange(buf, hdrSize, total);
                Frame frame = new Frame(
                        u32(buf, 4),
                        (int) frameLen,
                        buf[12],
                        buf[13] & 0xFF,
                        u16(buf, 14),
                        v2 ? u32(buf, 16) : 0L,
                        v2 ? u16(buf, 20) : 0,
                        v2 ? u16(buf, 22) : 0,
                        jpeg
                );
                consume(total);
                sink.onFrame(frame);
            }
        }
    }
}
