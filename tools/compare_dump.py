#!/usr/bin/env python3
"""Max absolute error between a device hex dump and a host float WAV."""

import struct
import sys


def load_float_wav(path):
    with open(path, "rb") as handle:
        blob = handle.read()
    if blob[0:4] != b"RIFF" or blob[8:12] != b"WAVE":
        raise SystemExit("not a RIFF WAVE: %s" % path)
    offset = 12
    audio_format = None
    channels = None
    bits = None
    data = None
    while offset + 8 <= len(blob):
        chunk = blob[offset:offset + 4]
        size = struct.unpack_from("<I", blob, offset + 4)[0]
        body = blob[offset + 8:offset + 8 + size]
        if chunk == b"fmt ":
            audio_format, channels, _rate, _byte_rate, _align, bits = struct.unpack_from("<HHIIHH", body)
        elif chunk == b"data":
            data = body
        offset += 8 + size + (size & 1)
    if audio_format != 3 or channels != 1 or bits != 32 or data is None:
        raise SystemExit("expected mono float32 WAV: %s" % path)
    count = len(data) // 4
    return list(struct.unpack("<%df" % count, data[:count * 4]))


def parse_dump(text, model):
    marker = "model %s\n" % model
    start = text.find(marker)
    if start < 0:
        raise SystemExit("dump has no model %s" % model)
    data_at = text.find("\nDATA\n", start)
    end_at = text.find("\nEND\n", data_at)
    if data_at < 0 or end_at < 0:
        raise SystemExit("dump for %s has no DATA/END" % model)
    words = text[data_at + len("\nDATA\n"):end_at].split()
    return [struct.unpack("<f", struct.pack("<I", int(word, 16)))[0] for word in words]


def main():
    if len(sys.argv) != 4:
        raise SystemExit("usage: compare_dump.py <monitor.log> <model-name> <golden.wav>")
    with open(sys.argv[1], "r", encoding="utf-8", errors="replace") as handle:
        text = handle.read()
    device = parse_dump(text, sys.argv[2])
    host = load_float_wav(sys.argv[3])
    if not device or len(device) > len(host):
        raise SystemExit("frame count device %d host %d" % (len(device), len(host)))
    error = max(abs(a - b) for a, b in zip(device, host))
    print("model %s frames %d of %d max_abs_error %.9g" % (sys.argv[2], len(device), len(host), error))


if __name__ == "__main__":
    main()
