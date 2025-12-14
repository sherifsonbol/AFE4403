import matplotlib
matplotlib.use("TkAgg")   # <-- critical on Windows

import sys
import time
import struct
from collections import deque

import serial
import matplotlib.pyplot as plt

# =========================
# Device protocol (your firmware)
# =========================
START_CMD = b"\x01"   # START_READ_ADC_REG_CMD
STOP_CMD  = b"\x06"   # STOP_READ_ADC_REG_CMD

SOT = 0x02
EOT = 0x03
CR  = 0x0D

FRAME_LEN = 12
HDR = bytes([0x01, SOT])  # txString[0]=0x01, txString[1]=SOT

# =========================
# Config
# =========================
PORT = "COM4"          # <-- change if needed
BAUD = 115200          # CDC ignores baud, but pyserial needs one
WINDOW_SECONDS = 10    # plot window width in seconds
ASSUMED_FS = 50        # only affects x-axis scaling; adjust later once you lock DRDY rate
MAX_SAMPLES = WINDOW_SECONDS * ASSUMED_FS


def u24_le_to_int(b0: int, b1: int, b2: int) -> int:
    """Convert 24-bit little-endian to signed 32-bit int (sign-extend)."""
    v = b0 | (b1 << 8) | (b2 << 16)
    if v & 0x800000:  # sign bit of 24-bit
        v -= 1 << 24
    return v


class FrameParser:
    """Robust parser that can recover alignment by searching for header."""
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)

    def next_frame(self):
        """
        Returns (red, ir, ctr) or None if not enough data yet.
        Frame format (12 bytes):
          0: 0x01
          1: 0x02 (SOT)
          2-4: RED-AMB (24b LE)
          5-7: IR-AMB  (24b LE)
          8-9: frameCounter (16b LE)
          10: 0x03 (EOT)
          11: 0x0D (CR)
        """
        # Need at least a frame
        if len(self.buf) < FRAME_LEN:
            return None

        # Find header
        idx = self.buf.find(HDR)
        if idx == -1:
            # No header: keep only last byte (in case header spans boundary)
            self.buf = self.buf[-1:]
            return None

        # Drop leading garbage
        if idx > 0:
            del self.buf[:idx]

        if len(self.buf) < FRAME_LEN:
            return None

        frame = self.buf[:FRAME_LEN]

        # Validate tail bytes
        if frame[10] != EOT or frame[11] != CR:
            # Bad alignment: drop first byte and retry next call
            del self.buf[0:1]
            return None

        # Extract fields
        red = u24_le_to_int(frame[2], frame[3], frame[4])
        ir  = u24_le_to_int(frame[5], frame[6], frame[7])
        ctr = frame[8] | (frame[9] << 8)

        # Consume frame
        del self.buf[:FRAME_LEN]
        return red, ir, ctr


def main():
    ser = serial.Serial(PORT, BAUD, timeout=0.1)

    # --- ADD THESE LINES ---
    ser.setDTR(True)
    ser.setRTS(True)
    time.sleep(0.5)
    # ----------------------

    time.sleep(1.5)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    ser.write(START_CMD)
    ser.flush()
    print("START sent")

    print(f"Opening {PORT} ...")
    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    time.sleep(1.5)          # <-- IMPORTANT: let CDC settle
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    
    ser.write(START_CMD)
    ser.flush()
    print("START sent")
    ser.flush()
    print("Sent START (0x01). Streaming should begin.")

    parser = FrameParser()

    red_buf = deque(maxlen=MAX_SAMPLES)
    ir_buf  = deque(maxlen=MAX_SAMPLES)
    t_buf   = deque(maxlen=MAX_SAMPLES)

    # Plot setup
    plt.ion()
    plt.show(block=False)
    fig, ax = plt.subplots()
    line_red, = ax.plot([], [], label="RED-AMB")
    line_ir,  = ax.plot([], [], label="IR-AMB")
    ax.set_title("AFE4403 Live PPG (binary CDC)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("ADC units (24-bit)")
    ax.legend(loc="upper right")

    start_time = time.time()
    last_plot = 0.0
    plot_hz = 10  # update plot ~20 fps

    last_ctr = None
    dropped = 0

    try:
        while True:
            chunk = ser.read(4096)
            if chunk:
                parser.feed(chunk)

                while True:
                    f = parser.next_frame()
                    if f is None:
                        break
                    red, ir, ctr = f

                    # Drop detection (16-bit counter)
                    if last_ctr is not None:
                        expected = (last_ctr + 1) & 0xFFFF
                        if ctr != expected:
                            # could be multiple drops or wrap
                            # count as at least one drop event
                            dropped += 1
                    last_ctr = ctr

                    now = time.time() - start_time
                    red_buf.append(red)
                    ir_buf.append(ir)
                    t_buf.append(now)

            # Plot refresh
            now_wall = time.time()
            if (now_wall - last_plot) >= (1.0 / plot_hz) and len(t_buf) > 5:
                last_plot = now_wall

                # Use relative time window
                t0 = t_buf[0]
                t = [x - t0 for x in t_buf]

                line_red.set_data(t, list(red_buf))
                line_ir.set_data(t, list(ir_buf))

                ax.set_xlim(max(0, t[-1] - WINDOW_SECONDS), t[-1])
                plt.pause(0.02)
                ax.set_title(f"AFE4403 Live PPG  |  frames={len(t_buf)}  dropEvents={dropped}")
                plt.pause(0.001)

    except KeyboardInterrupt:
        print("\nStopping...")

    finally:
        # Send STOP (best effort)
        try:
            ser.write(STOP_CMD)
            ser.flush()
            print("Sent STOP (0x06).")
        except Exception:
            pass

        try:
            ser.close()
        except Exception:
            pass

        plt.ioff()
        plt.show()


if __name__ == "__main__":
    main()
