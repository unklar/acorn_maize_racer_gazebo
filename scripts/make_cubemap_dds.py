#!/usr/bin/env python3
"""Pack the six Yokohama2 cubemap faces into an uncompressed DDS cubemap.

The Gazebo Ogre2 skybox loads .dds cube textures.  Source faces are the
standard +X -X +Y -Y +Z -Z JPGs from Emil Persson (CC BY 3.0).
"""
import argparse
import os
import struct
from PIL import Image

FACE_ORDER = ("posx", "negx", "posy", "negy", "posz", "negz")


def mip_chain(img):
    imgs = [img]
    w, h = img.size
    while w > 1 or h > 1:
        w = max(1, w // 2)
        h = max(1, h // 2)
        imgs.append(img.resize((w, h), Image.LANCZOS))
    return imgs


def write_dds(faces, path):
    size = faces[0].size[0]
    mips = mip_chain(faces[0])
    with open(path, "wb") as f:
        f.write(b"DDS ")
        f.write(struct.pack("<I", 124))
        flags = 0x1 | 0x2 | 0x4 | 0x8 | 0x1000 | 0x20000
        f.write(struct.pack("<I", flags))              # dwFlags
        f.write(struct.pack("<I", size))               # height
        f.write(struct.pack("<I", size))               # width
        f.write(struct.pack("<I", size * 4))           # pitch
        f.write(struct.pack("<I", 0))                  # depth
        f.write(struct.pack("<I", len(mips)))          # mip count
        f.write(b"\0" * 44)                            # reserved
        # DDS_PIXELFORMAT
        f.write(struct.pack("<I", 32))
        f.write(struct.pack("<I", 0x41))               # RGB | ALPHAPIXELS
        f.write(struct.pack("<I", 0))                  # fourCC
        f.write(struct.pack("<I", 32))                 # bit count
        f.write(struct.pack("<I", 0x00FF0000))         # R
        f.write(struct.pack("<I", 0x0000FF00))         # G
        f.write(struct.pack("<I", 0x000000FF))         # B
        f.write(struct.pack("<I", 0xFF000000))         # A
        caps = 0x8 | 0x1000 | 0x400000                 # COMPLEX|TEXTURE|MIPMAP
        caps2 = 0x200 | 0x400 | 0x800 | 0x1000 | 0x2000 | 0x4000 | 0x8000
        f.write(struct.pack("<I", caps))
        f.write(struct.pack("<I", caps2))
        f.write(struct.pack("<I", 0))
        f.write(struct.pack("<I", 0))
        f.write(struct.pack("<I", 0))
        # Faces: for each mip, +X -X +Y -Y +Z -Z.  DDS stores BGRA.
        for mip in range(len(mips)):
            m = mips[mip]
            for img in faces:
                mm = m if img is faces[0] else img.resize(m.size, Image.LANCZOS)
                rgba = mm.convert("RGBA")
                data = rgba.tobytes()
                # RGBA -> BGRA
                out = bytearray(len(data))
                out[0::4] = data[2::4]
                out[1::4] = data[1::4]
                out[2::4] = data[0::4]
                out[3::4] = data[3::4]
                f.write(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, help="directory with posx.jpg ... negz.jpg")
    ap.add_argument("--out", required=True)
    ap.add_argument("--size", type=int, default=1024)
    args = ap.parse_args()
    faces = []
    for name in FACE_ORDER:
        img = Image.open(os.path.join(args.src, name + ".jpg")).convert("RGB")
        img = img.resize((args.size, args.size), Image.LANCZOS)
        faces.append(img)
    write_dds(faces, args.out)
    print("wrote", args.out, os.path.getsize(args.out), "bytes")


if __name__ == "__main__":
    main()
