import cv2
import numpy as np
import serial

PORT = "/dev/ttyACM0"
BAUD = 2000000
W, H = 320, 240
FRAME_BYTES = W * H  # Changed from W * H * 2 (now 76,800 bytes)
SYNC = b"\xaa\x55\xaa\x55"

ser = serial.Serial(PORT, BAUD, timeout=2)
ser.reset_input_buffer()

buf = bytearray()
print("Streaming grayscale... press 'q' in the video window to quit.")

while True:
  buf.extend(ser.read(4096))
  idx = buf.find(SYNC)
  if idx != -1:
    del buf[: idx + len(SYNC)]
    while len(buf) < FRAME_BYTES:
      buf.extend(ser.read(FRAME_BYTES - len(buf)))

    raw = bytes(buf[:FRAME_BYTES])
    del buf[:FRAME_BYTES]

    # Changed: direct 8-bit grayscale reshape (no RGB565 unpacking)
    gray = np.frombuffer(raw, dtype=np.uint8).reshape(H, W)

    cv2.imshow("STM32H753ZI Grayscale", gray)
    if cv2.waitKey(1) & 0xFF == ord("q"):
      break

ser.close()
cv2.destroyAllWindows()