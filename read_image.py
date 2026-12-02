import numpy as np
from PIL import Image

d = np.fromfile("/home/rohanbendapudi/frame2.bin", dtype=">u2").reshape(
    240, 320
)  # OV2640 sends high byte first
r = ((d >> 11) & 0x1F) << 3
g = ((d >> 5) & 0x3F) << 2
b = (d & 0x1F) << 3
Image.fromarray(np.dstack([r, g, b]).astype(np.uint8)).save("frame.png")
