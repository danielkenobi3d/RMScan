"""Converts model.glb into the simple file that the headset app draws.

Little-endian layout: b"RMSM", version (1), number of parts, then for each part
vertex count, index count, JPEG size (all uint32), positions (3 float32 per
vertex), texture coordinates (2 float32, origin at the image's top left),
indices (uint32) and the JPEG bytes. Metres, y up. The origin is the middle of
the model's footprint, so that y = 0 is its lowest point.
"""

import io
import json
import struct

import numpy as np
from PIL import Image

MAX_TEXTURE = 4096
MAX_TRIANGLES = 2_000_000
COMPONENTS = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
WIDTHS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}


class ModelError(Exception):
    pass


def read_glb(data):
    """Yields (positions, texture coordinates, indices, image bytes) for each part."""
    if data[:4] != b"glTF":
        raise ModelError("The model is not a GLB file.")
    json_size = struct.unpack_from("<I", data, 12)[0]
    gltf = json.loads(data[20:20 + json_size])
    binary = data[20 + json_size + 8:]

    if any(key in node for node in gltf.get("nodes", []) for key in ("matrix", "translation", "rotation", "scale")):
        raise ModelError("The model has moved nodes, which this program does not support.")

    def view(index):
        v = gltf["bufferViews"][index]
        if "byteStride" in v:
            raise ModelError("The model has interleaved data, which this program does not support.")
        start = v.get("byteOffset", 0)
        return binary[start:start + v["byteLength"]]

    def accessor(index):
        a = gltf["accessors"][index]
        width = WIDTHS[a["type"]]
        values = np.frombuffer(view(a["bufferView"]), COMPONENTS[a["componentType"]],
                               a["count"] * width, a.get("byteOffset", 0))
        return values.reshape(-1, width) if width > 1 else values

    for mesh in gltf["meshes"]:
        for primitive in mesh["primitives"]:
            if primitive.get("mode", 4) != 4 or "TEXCOORD_0" not in primitive["attributes"]:
                raise ModelError("The model has a part without triangles or without a texture.")
            material = gltf["materials"][primitive["material"]]
            texture = material["pbrMetallicRoughness"]["baseColorTexture"]["index"]
            image = gltf["images"][gltf["textures"][texture]["source"]]
            positions = accessor(primitive["attributes"]["POSITION"])
            indices = accessor(primitive["indices"]) if "indices" in primitive else np.arange(len(positions))
            yield positions, accessor(primitive["attributes"]["TEXCOORD_0"]), indices, view(image["bufferView"])


def small_enough_jpeg(data):
    image = Image.open(io.BytesIO(data))
    if image.format == "JPEG" and image.mode == "RGB" and max(image.size) <= MAX_TEXTURE:
        return data
    image = image.convert("RGB")
    image.thumbnail((MAX_TEXTURE, MAX_TEXTURE), Image.LANCZOS)
    out = io.BytesIO()
    image.save(out, "JPEG", quality=92)
    return out.getvalue()


def convert(glb_path, output_path):
    try:
        parts = list(read_glb(glb_path.read_bytes()))
    except (KeyError, IndexError, ValueError, struct.error) as problem:
        raise ModelError(f"The model file could not be read ({problem!r}).") from problem
    if not parts:
        raise ModelError("The model is empty.")
    triangles = sum(len(indices) for _, _, indices, _ in parts) // 3
    if triangles > MAX_TRIANGLES:
        raise ModelError(f"The model has {triangles} triangles; the headset app takes up to {MAX_TRIANGLES}.")

    everything = np.concatenate([positions for positions, _, _, _ in parts])
    low, high = everything.min(0), everything.max(0)
    origin = np.array([(low[0] + high[0]) / 2, low[1], (low[2] + high[2]) / 2])

    chunks = [b"RMSM", struct.pack("<2I", 1, len(parts))]
    for positions, texture, indices, image in parts:
        jpeg = small_enough_jpeg(image)
        chunks += [struct.pack("<3I", len(positions), len(indices), len(jpeg)),
                   (positions - origin).astype("<f4").tobytes(), texture.astype("<f4").tobytes(),
                   indices.astype("<u4").tobytes(), jpeg]
    partial = output_path.with_name(output_path.name + ".partial")
    partial.write_bytes(b"".join(chunks))
    partial.replace(output_path)
