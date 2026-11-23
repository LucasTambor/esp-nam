#!/usr/bin/env python3
"""Convert a .nam file into an ENB1 blob.

The blob keeps the config JSON and stores every weights array as little-endian
float32. Nested arrays become {"enam": [offset, count]} inside the config.
Top-level weights stay out of the config and occupy the front of the float table.
Offsets are into that one table. This matches nam::dspData: top-level weights
feed dspData.weights, and SlimmableContainer reads nested weights from config.
"""

import array
import json
import struct
import sys

MAGIC = b"ENB1"


def extract_weights(obj, weights):
    if isinstance(obj, dict):
        out = {}
        for key, value in obj.items():
            if key == "weights" and isinstance(value, list):
                offset = len(weights)
                weights.extend(float(item) for item in value)
                out[key] = {"enam": [offset, len(value)]}
            else:
                out[key] = extract_weights(value, weights)
        return out
    if isinstance(obj, list):
        return [extract_weights(item, weights) for item in obj]
    return obj


def convert(model):
    weights = []
    top = model.get("weights", [])
    if not isinstance(top, list):
        raise SystemExit("top-level weights is not a list")
    weights.extend(float(item) for item in top)
    top_count = len(top)
    config = extract_weights(model["config"], weights)
    metadata = model["metadata"] if "metadata" in model else None
    sample_rate = float(model["sample_rate"]) if "sample_rate" in model else -1.0
    version = model["version"].encode("ascii")
    architecture = model["architecture"].encode("ascii")
    config_bytes = json.dumps(config, separators=(",", ":"), ensure_ascii=True).encode("ascii")
    meta_bytes = json.dumps(metadata, separators=(",", ":"), ensure_ascii=True).encode("ascii")
    header = struct.pack(
        "<4sIIIIII",
        MAGIC,
        len(version),
        len(architecture),
        len(config_bytes),
        len(meta_bytes),
        top_count,
        len(weights),
    ) + struct.pack("<d", sample_rate)
    payload = header + version + architecture + config_bytes + meta_bytes
    raw = array.array("f", weights)
    if sys.byteorder != "little":
        raw.byteswap()
    payload += raw.tobytes()
    return payload


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: nam_to_blob.py <model.nam> <model.enb>")
    with open(sys.argv[1], "r", encoding="utf-8") as handle:
        model = json.load(handle)
    blob = convert(model)
    with open(sys.argv[2], "wb") as handle:
        handle.write(blob)


if __name__ == "__main__":
    main()
