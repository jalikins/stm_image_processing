import cv2
import numpy as np
import serial

PORT = "/dev/ttyACM0"
BAUD = 2000000
W, H = 320, 240
FRAME_BYTES = W * H
SYNC = b"\xaa\x55\xaa\x55"
FPS_SYNC = b"\xaa\x55\xaa\x66"

ser = serial.Serial(PORT, BAUD, timeout=2)
ser.reset_input_buffer()

buf = bytearray()
fps = ""
print("Streaming grayscale... press 'q' in the video window to quit.")

while True:
    buf.extend(ser.read(4096))
    idx = buf.find(SYNC)
    fidx = buf.find(FPS_SYNC)

    # fps message comes first
    if fidx != -1 and (idx == -1 or fidx < idx):
        del buf[: fidx + len(FPS_SYNC)]
        while len(buf) < 1:
            buf.extend(ser.read(1))
        n = buf[0]
        while len(buf) < n + 1:
            buf.extend(ser.read(n + 1 - len(buf)))

        fps = buf[1 : n + 1].decode(errors="ignore")
        del buf[: n + 1]
        print(fps)

    elif idx != -1:
        del buf[: idx + len(SYNC)]
        while len(buf) < FRAME_BYTES:
            buf.extend(ser.read(FRAME_BYTES - len(buf)))

        raw = bytes(buf[:FRAME_BYTES])
        del buf[:FRAME_BYTES]

        gray = np.frombuffer(raw, dtype=np.uint8).reshape(H, W).copy()
        cv2.putText(gray, fps, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, 255, 1)

        cv2.imshow("STM32H753ZI Grayscale", gray)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

ser.close()
cv2.destroyAllWindows()
