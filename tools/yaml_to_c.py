#!/usr/bin/env python3
"""
Pollux Hybrid Scene YAML -> Static C11/C++ Header Compiler
Target: ESP32-S3-Touch-AMOLED-1.43C (466x466 RGB565, Q8/Q14/Q16.16 fixed-point)

Usage:
    python tools/yaml_to_c.py <input.yaml> -o <output.h> [--prefix pollux_scene] [--swap-rgb565] [--bake-view-table]
"""

import argparse
import json
import math
import os
import re
import struct
import sys

try:
    import yaml
    HAS_PYYAML = True
except ImportError:
    HAS_PYYAML = False


def pack_rgb565(r, g, b, swap_bytes=False):
    r = max(0, min(255, int(r)))
    g = max(0, min(255, int(g)))
    b = max(0, min(255, int(b)))
    c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    if swap_bytes:
        c = ((c & 0xFF) << 8) | ((c >> 8) & 0xFF)
    return c


def to_q8(v):
    return int(round(float(v) * 256.0))


def to_q14(v):
    return max(-32768, min(32767, int(round(float(v) * 16384.0))))


def to_q16(v):
    return int(round(float(v) * 65536.0))


def hash2d(x, y, seed):
    h = (x * 374761393 + y * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    return (h ^ (h >> 16)) & 0xFFFFFFFF


def make_procedural_texture(kind, size=32, swap_bytes=False):
    size = max(4, min(256, int(size)))
    k = kind.lower()
    supported = {"checker", "ceramic", "bark", "wood", "soil", "moss", "water", "white"}
    if k not in supported:
        raise ValueError(f"Unsupported procedural texture kind: {kind}")
    pixels = []
    for y in range(size):
        for x in range(size):
            rnd = hash2d(x, y, 77)
            jitter = int(rnd % 21) - 10
            if k == "checker":
                cell = (((x * 4) // size) + ((y * 4) // size)) % 2 == 0
                r, g, b = (235, 235, 235) if cell else (58, 68, 88)
            elif k == "white":
                r = g = b = 255
            elif k == "ceramic":
                band = 18 if y < size // 6 else 0
                speckle = -28 if (rnd % 29) == 0 else (12 if (rnd % 17) == 0 else 0)
                r = 184 + band + jitter // 2 + speckle
                g = 196 + band + jitter // 2 + speckle
                b = 202 + band + jitter // 2 + speckle
            elif k == "bark":
                wave = math.sin(x * 0.75 + math.sin(y * 0.35) * 1.6)
                ridge = int(wave * 18.0)
                r = 108 + ridge + jitter
                g = 76 + ridge + jitter // 2
                b = 56 + ridge // 2 + jitter // 2
            elif k == "wood":
                grain = math.sin(y * 0.65 + x * 0.12)
                gd = int(grain * 16.0)
                r = 156 + gd + jitter // 2
                g = 112 + gd + jitter // 2
                b = 72 + gd // 2 + jitter // 2
            elif k == "soil":
                pebble = 24 if (rnd % 11) == 0 else (-18 if (rnd % 7) == 0 else 0)
                r = 74 + pebble + jitter
                g = 56 + pebble + jitter
                b = 42 + pebble + jitter // 2
            elif k == "moss":
                tuft = 22 if (rnd % 5) == 0 else (-20 if (rnd % 9) == 0 else 0)
                r = 72 + tuft + jitter // 2
                g = 142 + tuft + jitter
                b = 64 + tuft // 2 + jitter // 2
            elif k == "water":
                wv = int(math.sin((x + y) * 0.45) * 18.0)
                r = 46 + wv // 2
                g = 148 + wv + jitter // 2
                b = 212 + wv + jitter // 2
            else:
                r = g = b = 180 + jitter
            pixels.append(pack_rgb565(r, g, b, swap_bytes))
    return size, size, pixels


def load_texture_file(filepath, swap_bytes=False, channel="color"):
    with open(filepath, "rb") as f:
        data = f.read()
    grayscale = channel != "color"
    if len(data) >= 54 and data[:2] == b"BM":
        pixel_offset = struct.unpack_from("<I", data, 10)[0]
        w, h_raw = struct.unpack_from("<ii", data, 18)
        bpp, comp = struct.unpack_from("<HI", data, 28)
        if bpp != 24 or comp != 0 or w <= 0 or h_raw == 0:
            raise ValueError(f"Unsupported BMP (need 24-bit uncompressed): {filepath}")
        top_down = h_raw < 0
        h = abs(h_raw)
        stride = ((w * 3 + 3) // 4) * 4
        if pixel_offset < 54 or pixel_offset + stride * h > len(data):
            raise ValueError(f"Truncated/invalid BMP pixels: {filepath}")
        pixels = []
        for y in range(h):
            src_y = y if top_down else (h - 1 - y)
            row_off = pixel_offset + src_y * stride
            for x in range(w):
                b = data[row_off + x * 3 + 0]
                g = data[row_off + x * 3 + 1]
                r = data[row_off + x * 3 + 2]
                pixels.append((77 * r + 150 * g + 29 * b) >> 8 if grayscale
                              else pack_rgb565(r, g, b, swap_bytes))
        return w, h, pixels

    if len(data) >= 12 and data[:2] == b"P6":
        pos = 2
        def next_tok():
            nonlocal pos
            while pos < len(data):
                if data[pos:pos + 1] == b"#":
                    while pos < len(data) and data[pos:pos + 1] != b"\n":
                        pos += 1
                elif data[pos:pos + 1].isspace():
                    pos += 1
                else:
                    break
            start = pos
            while pos < len(data) and not data[pos:pos + 1].isspace() and data[pos:pos + 1] != b"#":
                pos += 1
            return data[start:pos].decode("ascii")
        w = int(next_tok())
        h = int(next_tok())
        maxv = int(next_tok())
        if w <= 0 or h <= 0 or maxv != 255 or pos >= len(data) or pos + w * h * 3 > len(data):
            raise ValueError(f"Invalid P6 PPM: {filepath}")
        pos += 1
        pixels = []
        for i in range(w * h):
            r = data[pos + i * 3 + 0]
            g = data[pos + i * 3 + 1]
            b = data[pos + i * 3 + 2]
            pixels.append((77 * r + 150 * g + 29 * b) >> 8 if grayscale
                          else pack_rgb565(r, g, b, swap_bytes))
        return w, h, pixels

    raise ValueError(f"Unsupported texture format: {filepath}")


def generate_procedural_bitmask(kind):
    k = kind.lower()
    if k == "bonsai_foliage_vol":
        w, h = 32, 32
        planes = bytearray(w * h)
        for s in range(8):
            t = s / 7.0
            rad = 13.5 * math.sin(0.35 + t * 2.25)
            cx = 15.5 + math.sin(t * 3.1) * 1.4
            cy = 15.5 + math.cos(t * 2.4) * 1.2
            for y in range(h):
                for x in range(w):
                    dx, dy = x - cx, y - cy
                    ang = math.atan2(dy, dx)
                    lobe = 1.0 + 0.16 * math.sin(ang * 5.0 + s * 0.9) + 0.10 * math.cos(ang * 3.0 - s * 0.7)
                    if math.hypot(dx, dy * 1.12) <= rad * lobe:
                        planes[y * w + x] |= (1 << s)
        return w, h, bytes(planes)

    if k == "lantern_multiview":
        w, h = 24, 32
        planes = bytearray(w * h)
        for v in range(8):
            ang = (v / 7.0) * 1.5707963
            win_x = 11.5 + math.sin(ang - 0.7854) * 3.2
            for y in range(h):
                for x in range(w):
                    on = False
                    if 2 <= y <= 4 and abs(x - 11.5) <= (1.8 if y == 3 else 0.9):
                        on = True
                    if 5 <= y <= 10 and abs(x - 11.5) <= 2.0 + (y - 5) * 1.55 + 0.8 * math.sin(ang * 2.0):
                        on = True
                    if 11 <= y <= 18 and abs(x - 11.5) <= 4.6 + 0.9 * math.sin(ang * 2.0):
                        on = not (13 <= y <= 16 and abs(x - win_x) <= 1.2)
                    if 19 <= y <= 21 and abs(x - 11.5) <= 6.2:
                        on = True
                    if 22 <= y <= 27 and abs(x - 11.5) <= 2.3:
                        on = True
                    if 28 <= y <= 30 and abs(x - 11.5) <= 5.5 + (y - 28):
                        on = True
                    if on:
                        planes[y * w + x] |= (1 << v)
        return w, h, bytes(planes)

    # petal_anim
    w, h = 24, 24
    planes = bytearray(w * h)
    for f in range(8):
        ph = f * (6.2831853 / 8.0)
        petals = [
            (6.0 + math.sin(ph) * 2.5, 6.0 + (f * 2.2) % 16.0, 2.1, 1.3),
            (17.0 + math.cos(ph) * 2.0, 3.0 + (f * 2.0 + 7.0) % 18.0, 1.8, 1.2),
            (11.5 + math.sin(ph + 1.4) * 3.0, 11.0 + math.cos(ph) * 2.5, 1.6, 1.6),
            (4.0 + (f * 2.4) % 16.0, 19.0 + math.sin(ph) * 1.8, 1.5, 1.1),
        ]
        for y in range(h):
            for x in range(w):
                for cx, cy, rx, ry in petals:
                    if ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2 <= 1.0:
                        planes[y * w + x] |= (1 << f)
                        break
    return w, h, bytes(planes)


def transform_uv(u, v, uv_tf):
    su = u * float(uv_tf.get("scale_u", 1.0))
    sv = v * float(uv_tf.get("scale_v", 1.0))
    rot = float(uv_tf.get("rot", 0.0))
    if abs(rot) > 1e-4:
        rad = math.radians(rot)
        ca, sa = math.cos(rad), math.sin(rad)
        cu, cv = su - 0.5, sv - 0.5
        su = cu * ca - cv * sa + 0.5
        sv = cu * sa + cv * ca + 0.5
    return su + float(uv_tf.get("offset_u", 0.0)), sv + float(uv_tf.get("offset_v", 0.0))


def load_yaml_or_json(path):
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    if HAS_PYYAML:
        return yaml.safe_load(text)
    lines = [ln for ln in text.splitlines() if not ln.lstrip().startswith("#")]
    return json.loads("\n".join(lines))


def compute_face_normal(prim):
    if "normal" in prim and len(prim["normal"]) >= 3:
        nx, ny, nz = [float(x) for x in prim["normal"][:3]]
    else:
        vs = prim.get("vertices", [])
        if len(vs) < 3:
            return 0.0, 0.0, 1.0
        ax = float(vs[1]["x"]) - float(vs[0]["x"])
        ay = float(vs[1]["y"]) - float(vs[0]["y"])
        az = float(vs[1]["z"]) - float(vs[0]["z"])
        bx = float(vs[2]["x"]) - float(vs[0]["x"])
        by = float(vs[2]["y"]) - float(vs[0]["y"])
        bz = float(vs[2]["z"]) - float(vs[0]["z"])
        nx = ay * bz - az * by
        ny = az * bx - ax * bz
        nz = ax * by - ay * bx
    nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
    if nlen > 1e-6:
        return nx / nlen, ny / nlen, nz / nlen
    return 0.0, 0.0, 1.0


def reject_runtime_expressions(value, path):
    if isinstance(value, dict):
        for key, child in value.items():
            child_path = f"{path}.{key}"
            if key.endswith("_expr"):
                raise ValueError(f"{child_path} uses unsupported runtime expressions")
            reject_runtime_expressions(child, child_path)
    elif isinstance(value, list):
        for index, child in enumerate(value):
            reject_runtime_expressions(child, f"{path}[{index}]")


def compile_scene(yaml_path, out_h_path, prefix, swap_rgb565, bake_view_table):
    doc = load_yaml_or_json(yaml_path)
    yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
    primitives = doc.get("primitives", [])
    if not isinstance(primitives, list):
        raise ValueError("primitives must be a list")
    if len(primitives) > 256:
        raise ValueError("Firmware scenes support at most 256 primitives")
    primitive_ids = set()
    for index, primitive in enumerate(primitives):
        if not isinstance(primitive, dict):
            raise ValueError(f"primitives[{index}] must be an object")
        reject_runtime_expressions(primitive, f"primitives[{index}]")
        primitive_type = str(primitive.get("type", "convex_poly")).lower()
        if primitive_type not in ("convex_poly", "bitmask_1bit", "bitmask", "1bit", "ellipse", "volume_pair", "postproc_layer"):
            raise ValueError(f"primitives[{index}] has unsupported type: {primitive_type}")
        primitive_id = int(primitive.get("id", index + 1))
        if not 0 <= primitive_id <= 65535 or primitive_id in primitive_ids:
            raise ValueError(f"primitives[{index}] has invalid or duplicate id: {primitive_id}")
        primitive_ids.add(primitive_id)
        cull = str(primitive.get("cull", "default")).lower()
        if cull not in ("default", "backface", "none"):
            raise ValueError(f"primitives[{index}] has unsupported cull mode: {cull}")
        if primitive_type == "convex_poly":
            vertices = primitive.get("vertices", [])
            if not isinstance(vertices, list) or not 3 <= len(vertices) <= 65535:
                raise ValueError(f"primitives[{index}] requires 3..65535 polygon vertices")
        if primitive_type in ("bitmask_1bit", "bitmask", "1bit"):
            mode = str(primitive.get("mode", "anim")).lower()
            if mode not in ("anim", "multiview", "multi_view", "volume"):
                raise ValueError(f"primitives[{index}] has unsupported bitmask mode: {mode}")
            if mode in ("multiview", "multi_view") and primitive.get("view_axis", "angle_z") not in ("angle_x", "angle_y", "angle_z"):
                raise ValueError(f"primitives[{index}] has unsupported multiview axis: {primitive.get('view_axis')}")
    bg = doc.get("background", [11, 15, 24])
    bg565 = pack_rgb565(bg[0], bg[1], bg[2], swap_rgb565)
    world_scale = float(doc.get("world_scale", 1.0))
    cam = doc.get("camera", {})
    default_pitch = float(cam.get("default_pitch", 28.0))
    default_yaw = float(cam.get("default_yaw", 45.0))

    # 1. Textures
    tex_records = []
    tex_id_to_idx = {}
    tex_pixels_flat = []
    tex_gray_flat = []
    tex_channels = {}
    for tex_index, tn in enumerate(doc.get("textures", [])):
        if not isinstance(tn, dict):
            raise ValueError(f"textures[{tex_index}] must be an object")
        tid = str(tn.get("id", ""))
        if not tid:
            raise ValueError(f"textures[{tex_index}] has no id")
        if tid in tex_id_to_idx:
            raise ValueError(f"duplicate texture id: {tid}")
        channel = str(tn.get("channel", "color")).lower()
        if channel not in ("color", "alpha", "height"):
            raise ValueError(f"textures[{tex_index}] has unsupported channel: {channel}")
        if "file" in tn:
            fp = os.path.join(yaml_dir, tn["file"])
            w, h, px = load_texture_file(fp, swap_rgb565, channel)
        else:
            kind = tn.get("kind", tn.get("procedural", "checker"))
            sz = int(tn.get("size", 32))
            w, h, px = make_procedural_texture(kind, sz, swap_rgb565)
            if channel != "color":
                px = [((77 * (((c >> 11) & 0x1F) * 255 // 31) +
                       150 * (((c >> 5) & 0x3F) * 255 // 63) +
                       29 * ((c & 0x1F) * 255 // 31)) >> 8) for c in px]
        tex_id_to_idx[tid] = len(tex_records)
        tex_channels[tid] = channel
        if channel == "color":
            pixel_offset, gray_offset = len(tex_pixels_flat), 0xFFFFFFFF
            tex_pixels_flat.extend(px)
        else:
            pixel_offset, gray_offset = 0xFFFFFFFF, len(tex_gray_flat)
            tex_gray_flat.extend(px)
        tex_records.append((tid, pixel_offset, gray_offset, w, h, channel))

    # 2. Primitives
    verts_flat = []
    bitplanes_flat = []
    prim_records = []

    lx, ly, lz = 0.44, -0.58, 0.68
    for idx, pn in enumerate(doc.get("primitives", [])):
        tstr = str(pn.get("type", "convex_poly")).lower()
        cull = str(pn.get("cull", "default")).lower()
        flags = 0
        if pn.get("visible", True):
            flags |= 0x01
        if pn.get("detail_pass", False):
            flags |= 0x02

        z_bias_q8 = to_q8(pn.get("z_bias", 0.0))
        col = pn.get("color", [200, 200, 200, 255])
        col565 = pack_rgb565(col[0], col[1], col[2], swap_rgb565)
        alpha = int(col[3]) if len(col) >= 4 else 255
        bcol = pn.get("border_color", [20, 26, 36, 255])
        bcol565 = pack_rgb565(bcol[0], bcol[1], bcol[2], swap_rgb565)

        rec = {
            "id": int(pn.get("id", idx + 1)),
            "name": str(pn.get("name", f"prim_{idx}")),
            "type_enum": "POLLUX_PRIM_CONVEX_POLY",
            "flags": flags,
            "z_bias_q8": z_bias_q8,
            "render_order": int(pn.get("render_order", 255 if tstr == "postproc_layer" else -1)),
            "color565": col565,
            "alpha": alpha,
            "border_color565": bcol565,
            "height_tex_idx": -1,
            "alpha_tex_idx": -1,
            "parallax_strength_q8": to_q8(pn.get("parallax_strength", 0.0)),
            "parallax_max_offset_q16": to_q16(pn.get("parallax_max_offset", cam.get("parallax_max_offset", 0.04))),
        }

        if "texture" in pn:
            tid = str(pn["texture"])
            if tid not in tex_id_to_idx:
                raise ValueError(f"primitives[{idx}] references unknown texture: {tid}")
            if tex_channels[tid] != "color":
                raise ValueError(f"primitives[{idx}] color texture {tid} is not a color channel")
        if "height_texture" in pn:
            htid = str(pn["height_texture"])
            if htid not in tex_id_to_idx:
                raise ValueError(f"primitives[{idx}] references unknown height texture: {htid}")
            if tex_channels[htid] != "height":
                raise ValueError(f"primitives[{idx}] height texture {htid} is not a height channel")
            rec["height_tex_idx"] = tex_id_to_idx[htid]
        if "alpha_texture" in pn:
            atid = str(pn["alpha_texture"])
            if atid not in tex_id_to_idx:
                raise ValueError(f"primitives[{idx}] references unknown alpha texture: {atid}")
            if tex_channels[atid] != "alpha":
                raise ValueError(f"primitives[{idx}] alpha texture {atid} is not an alpha channel")
            rec["alpha_tex_idx"] = tex_id_to_idx[atid]
        if rec["render_order"] < -32768 or rec["render_order"] > 32767:
            raise ValueError(f"primitives[{idx}] render_order out of int16 range")

        if tstr in ("bitmask_1bit", "bitmask", "1bit"):
            rec["type_enum"] = "POLLUX_PRIM_BITMASK_1BIT"
            mstr = str(pn.get("mode", "anim")).lower()
            bmode = "POLLUX_BITMASK_ANIM"
            if mstr in ("multiview", "multi_view"):
                bmode = "POLLUX_BITMASK_MULTIVIEW"
            elif mstr == "volume":
                bmode = "POLLUX_BITMASK_VOLUME"
            if pn.get("dither_interp", False):
                rec["flags"] |= 0x10

            if "bitplanes_hex" in pn and "w" in pn and "h" in pn:
                mw, mh = int(pn["w"]), int(pn["h"])
                if mw <= 0 or mh <= 0 or mw > 65535 or mh > 65535:
                    raise ValueError(f"primitives[{idx}] has invalid bitmask dimensions")
                raw = bytes.fromhex(re.sub(r"\s+", "", pn["bitplanes_hex"]))
                if len(raw) != mw * mh:
                    raise ValueError(f"primitives[{idx}].bitplanes_hex must decode to exactly w*h bytes")
            else:
                mw, mh, raw = generate_procedural_bitmask(str(pn.get("generator", "petal_anim")))

            bp_off = len(bitplanes_flat)
            bitplanes_flat.extend(raw)

            step = pn.get("slice_step", [0.0, 0.0, 3.0])
            scols = pn.get("slice_colors", [])
            slice_565 = []
            slice_alpha = []
            if len(scols) >= 8:
                rec["flags"] |= 0x20
                for k in range(8):
                    slice_565.append(pack_rgb565(scols[k][0], scols[k][1], scols[k][2], swap_rgb565))
                    slice_alpha.append(int(scols[k][3]) if len(scols[k]) >= 4 else 255)
            else:
                slice_565 = [col565] * 8
                slice_alpha = [alpha] * 8
            axis = str(pn.get("view_axis", "angle_z")).lower()
            axis_id = {"angle_x": 0, "angle_y": 1, "angle_z": 2}.get(axis, 2)

            rec["bitmask"] = {
                "mode": bmode,
                "view_axis": axis_id,
                "bp_offset": bp_off,
                "w": mw,
                "h": mh,
                "x_q8": to_q8(pn.get("x", 0.0)),
                "y_q8": to_q8(pn.get("y", 0.0)),
                "z_q8": to_q8(pn.get("z", 0.0)),
                "scale_q8": to_q8(pn.get("scale", 1.0)),
                "fps_q8": to_q8(pn.get("fps", 8.0)),
                "angle_min_q8": to_q8(pn.get("angle_min", 0.0)),
                "angle_max_q8": to_q8(pn.get("angle_max", 90.0)),
                "step_x_q8": to_q8(step[0]),
                "step_y_q8": to_q8(step[1]),
                "step_z_q8": to_q8(step[2]),
                "slice_colors": slice_565,
                "slice_alpha": slice_alpha,
            }
        elif tstr == "volume_pair":
            rec["type_enum"] = "POLLUX_PRIM_VOLUME_PAIR"
            width, height = int(pn.get("w", 0)), int(pn.get("h", 0))
            if width <= 0 or height <= 0 or width > 65535 or height > 65535:
                raise ValueError(f"primitives[{idx}] has invalid volume_pair dimensions")
            slices = pn.get("slices", [])
            if len(slices) != 2:
                raise ValueError(f"primitives[{idx}].slices must contain exactly two entries")
            slice_records = []
            for side, source_slice in enumerate(slices):
                raw = bytes.fromhex(re.sub(r"\s+", "", str(source_slice.get("bitplanes_hex", ""))))
                if len(raw) != width * height:
                    raise ValueError(f"primitives[{idx}].slices[{side}].bitplanes_hex must decode to w*h bytes")
                bp_offset = len(bitplanes_flat)
                bitplanes_flat.extend(raw)
                vectors = {}
                for vector_name in ("origin", "normal", "axis_u", "axis_v"):
                    vector = source_slice.get(vector_name)
                    if not isinstance(vector, list) or len(vector) != 3:
                        raise ValueError(f"primitives[{idx}].slices[{side}].{vector_name} must have three values")
                    vectors[vector_name] = [to_q8(x) if vector_name == "origin" else to_q14(x)
                                            for x in vector]
                color = source_slice.get("color", [255, 255, 255, 255])
                if len(color) not in (3, 4):
                    raise ValueError(f"primitives[{idx}].slices[{side}].color must have 3 or 4 values")
                slice_records.append({
                    "bp_offset": bp_offset,
                    "origin": vectors["origin"],
                    "normal": vectors["normal"],
                    "axis_u": vectors["axis_u"],
                    "axis_v": vectors["axis_v"],
                    "step_q8": to_q8(source_slice.get("step", 0.0)),
                    "color565": pack_rgb565(color[0], color[1], color[2], swap_rgb565),
                    "alpha": int(color[3]) if len(color) >= 4 else 255,
                })
            blend_pitch = pn.get("blend_pitch", [10.0, 60.0])
            if not isinstance(blend_pitch, list) or len(blend_pitch) != 2 or float(blend_pitch[0]) >= float(blend_pitch[1]):
                raise ValueError(f"primitives[{idx}].blend_pitch must be an increasing pair")
            rec["volume_pair"] = {
                "w": width,
                "h": height,
                "x_q8": to_q8(pn.get("x", 0.0)),
                "y_q8": to_q8(pn.get("y", 0.0)),
                "z_q8": to_q8(pn.get("z", 0.0)),
                "scale_q8": to_q8(pn.get("scale", 1.0)),
                "blend_min_q8": to_q8(blend_pitch[0]),
                "blend_max_q8": to_q8(blend_pitch[1]),
                "deform_q8": to_q8(pn.get("deform_strength", 1.0)),
                "slices": slice_records,
            }
        elif tstr == "ellipse":
            rec["type_enum"] = "POLLUX_PRIM_ELLIPSE"
            if pn.get("draw_border", False):
                rec["flags"] |= 0x08
            axes = pn.get("ellipse_axes", [])
            has_axes = bool(axes)
            if has_axes and (len(axes) != 3 or any(not isinstance(axis, list) or len(axis) != 3 for axis in axes)):
                raise ValueError(f"primitives[{idx}].ellipse_axes must contain three 3D vectors")
            axes_q8 = [[to_q8(value) for value in axis] for axis in axes] if has_axes else [[0, 0, 0] for _ in range(3)]
            rec["ellipse"] = {
                "x_q8": to_q8(pn.get("x", 0.0)),
                "y_q8": to_q8(pn.get("y", 0.0)),
                "z_q8": to_q8(pn.get("z", 0.0)),
                "rx_q8": to_q8(pn.get("rx", 24.0)),
                "ry_q8": to_q8(pn.get("ry", 16.0)),
                "has_axes": int(has_axes),
                "axes_q8": axes_q8,
            }
        elif tstr in ("convex_poly", "postproc_layer"):
            if tstr == "postproc_layer":
                rec["type_enum"] = "POLLUX_PRIM_POSTPROC_LAYER"
            if tstr != "postproc_layer" and pn.get("backface_cull", True) and cull != "none":
                rec["flags"] |= 0x04
            if tstr != "postproc_layer" and cull == "backface":
                rec["flags"] |= 0x04
            if tstr != "postproc_layer" and pn.get("pixel_cull", True):
                rec["flags"] |= 0x40
            if tstr != "postproc_layer" and pn.get("draw_border", False):
                rec["flags"] |= 0x08
            use_lighting = bool(pn.get("use_lighting", True)) if tstr != "postproc_layer" else False
            nx, ny, nz = compute_face_normal(pn)
            shade = (0.54 + 0.46 * max(0.0, nx * lx + ny * ly + nz * lz)) if use_lighting else 1.0

            uv_tf = pn.get("uv_transform", {})
            vs = pn.get("vertices", [])
            v_off = len(verts_flat)
            for v in vs:
                tu, tv = transform_uv(float(v.get("u", 0.0)), float(v.get("v", 0.0)), uv_tf)
                verts_flat.append((
                    to_q8(v["x"]), to_q8(v["y"]), to_q8(v["z"]),
                    to_q16(tu), to_q16(tv),
                ))
            tid = str(pn.get("texture", ""))
            tex_idx = tex_id_to_idx.get(tid, -1)
            rec["poly"] = {
                "vert_offset": v_off,
                "vert_count": len(vs),
                "tex_idx": tex_idx,
                "height_tex_idx": rec["height_tex_idx"],
                "alpha_tex_idx": rec["alpha_tex_idx"],
                "parallax_strength_q8": rec["parallax_strength_q8"],
                "parallax_max_offset_q16": rec["parallax_max_offset_q16"],
                "render_order": rec["render_order"],
                "nx_q14": to_q14(nx),
                "ny_q14": to_q14(ny),
                "nz_q14": to_q14(nz),
                "shade_q8": max(0, min(65535, to_q8(shade))),
            }
            if tstr == "postproc_layer":
                layers = max(1, int(pn.get("layers", 1)))
                if layers > 255:
                    raise ValueError(f"primitives[{idx}].layers exceeds 255")
                blend_name = str(pn.get("blend", "screen")).lower()
                blend_enum = {
                    "screen": "POLLUX_POSTPROC_SCREEN",
                    "alpha": "POLLUX_POSTPROC_ALPHA",
                    "add": "POLLUX_POSTPROC_ADD",
                    "multiply": "POLLUX_POSTPROC_MULTIPLY",
                }.get(blend_name)
                if blend_enum is None:
                    raise ValueError(f"primitives[{idx}] has unsupported postproc blend: {blend_name}")
                rec["postproc"] = {
                    "poly": rec.pop("poly"),
                    "layers": layers,
                    "spacing_q8": to_q8(pn.get("spacing", 0.0)),
                    "deform_q8": max(0, min(256, to_q8(pn.get("deform_strength", 1.0)))),
                    "blend": blend_enum,
                }

        prim_records.append(rec)

    # 3. View Table
    vt = doc.get("view_table")
    draw_indices_flat = []
    test_indices_flat = []
    cell_records = []
    vt_enabled = False
    vt_p_min, vt_p_max, vt_p_cells = 10.0, 60.0, 0
    vt_y_min, vt_y_max, vt_y_cells = -15.0, 105.0, 0

    if isinstance(vt, dict) and vt.get("cells"):
        vt_enabled = True
        pr = vt.get("pitch_range", [10.0, 60.0])
        yr = vt.get("yaw_range", [-15.0, 105.0])
        if len(pr) != 2 or len(yr) != 2:
            raise ValueError("view_table pitch_range/yaw_range must contain two values")
        vt_p_min, vt_p_max = float(pr[0]), float(pr[1])
        vt_y_min, vt_y_max = float(yr[0]), float(yr[1])
        vt_p_cells = int(vt.get("pitch_cells", 0))
        vt_y_cells = int(vt.get("yaw_cells", 0))
        if vt_p_cells <= 0 or vt_y_cells <= 0 or len(vt["cells"]) != vt_p_cells * vt_y_cells:
            raise ValueError("view_table cell count must equal pitch_cells * yaw_cells")
        if not vt_p_min < vt_p_max or not vt_y_min < vt_y_max:
            raise ValueError("view_table ranges must be strictly increasing")
        for cell_index, c in enumerate(vt["cells"]):
            d_off = len(draw_indices_flat)
            d_list = [int(i) for i in c.get("draw", [])]
            t_off = len(test_indices_flat)
            t_list = [int(i) for i in c.get("test", [])]
            for list_name, indices in (("draw", d_list), ("test", t_list)):
                for primitive_index in indices:
                    if primitive_index < 0 or primitive_index >= len(primitives):
                        raise ValueError(f"view_table.cells[{cell_index}].{list_name} index out of range: {primitive_index}")
            draw_indices_flat.extend(d_list)
            test_indices_flat.extend(t_list)
            cell_records.append((d_off, len(d_list), t_off, len(t_list), 1 if c.get("dynamic_sort", False) else 0))
        if len(cell_records) > 65535 or len(draw_indices_flat) > 65535 or len(test_indices_flat) > 65535:
            raise ValueError("view_table data exceeds uint16 capacity")

    # Runtime culling avoids flash-resident view-table copies and handles table bounds.
    vt_enabled = False
    draw_indices_flat.clear()
    test_indices_flat.clear()
    cell_records.clear()

    # 4. Emit C11/C++20 Header
    up = prefix.upper()
    os.makedirs(os.path.dirname(os.path.abspath(out_h_path)), exist_ok=True)
    with open(out_h_path, "w", encoding="utf-8") as f:
        f.write(f"// Auto-generated by tools/yaml_to_c.py from {os.path.basename(yaml_path)}\n")
        f.write("// Target: Waveshare ESP32-S3-Touch-AMOLED-1.43C (466x466 RGB565)\n")
        f.write("#pragma once\n\n")
        f.write("#include <stdint.h>\n#include <stdbool.h>\n\n")
        f.write("#define POLLUX_HYBRID_SCENE_ABI_VERSION 2u\n\n")
        f.write("#ifndef POLLUX_HYBRID_SCENE_TYPES_DEFINED\n")
        f.write("#define POLLUX_HYBRID_SCENE_TYPES_DEFINED\n\n")
        f.write("typedef enum {\n    POLLUX_PRIM_CONVEX_POLY = 0,\n    POLLUX_PRIM_BITMASK_1BIT = 1,\n    POLLUX_PRIM_ELLIPSE = 2,\n    POLLUX_PRIM_VOLUME_PAIR = 3,\n    POLLUX_PRIM_POSTPROC_LAYER = 4\n} pollux_prim_type_t;\n\n")
        f.write("typedef enum {\n    POLLUX_BITMASK_ANIM = 0,\n    POLLUX_BITMASK_MULTIVIEW = 1,\n    POLLUX_BITMASK_VOLUME = 2\n} pollux_bitmask_mode_t;\n\n")
        f.write("typedef enum {\n    POLLUX_POSTPROC_SCREEN = 0,\n    POLLUX_POSTPROC_ALPHA = 1,\n    POLLUX_POSTPROC_ADD = 2,\n    POLLUX_POSTPROC_MULTIPLY = 3\n} pollux_postproc_blend_t;\n\n")
        f.write("#define POLLUX_FLAG_VISIBLE       (1u << 0)\n")
        f.write("#define POLLUX_FLAG_DETAIL_PASS   (1u << 1)\n")
        f.write("#define POLLUX_FLAG_BACKFACE_CULL (1u << 2)\n")
        f.write("#define POLLUX_FLAG_DRAW_BORDER   (1u << 3)\n")
        f.write("#define POLLUX_FLAG_DITHER_INTERP (1u << 4)\n")
        f.write("#define POLLUX_FLAG_SLICE_COLORS  (1u << 5)\n")
        f.write("#define POLLUX_FLAG_PIXEL_CULL    (1u << 6)\n\n")
        f.write("typedef struct {\n    int32_t x_q8, y_q8, z_q8;\n    int32_t u_q16, v_q16;\n} pollux_poly_vert_t;\n\n")
        f.write("typedef struct {\n    uint32_t pixel_offset;\n    uint32_t gray_offset;\n    uint16_t w, h;\n} pollux_tex_desc_t;\n\n")
        f.write("typedef struct {\n    uint16_t vert_offset;\n    uint16_t vert_count;\n    int16_t  tex_idx;\n    int16_t  height_tex_idx;\n    int16_t  alpha_tex_idx;\n    int32_t  parallax_strength_q8;\n    int32_t  parallax_max_offset_q16;\n    int16_t  nx_q14, ny_q14, nz_q14;\n    uint16_t shade_q8;\n} pollux_poly_data_t;\n\n")
        f.write("typedef struct {\n    pollux_bitmask_mode_t mode;\n    uint8_t view_axis;\n    uint32_t bp_offset;\n    uint16_t w, h;\n    int32_t  x_q8, y_q8, z_q8;\n    int32_t  scale_q8, fps_q8;\n    int32_t  angle_min_q8, angle_max_q8;\n    int32_t  step_x_q8, step_y_q8, step_z_q8;\n    uint16_t slice_colors[8];\n    uint8_t slice_alpha[8];\n} pollux_bitmask_data_t;\n\n")
        f.write("typedef struct {\n    int32_t x_q8, y_q8, z_q8;\n    int32_t rx_q8, ry_q8;\n    uint8_t has_axes;\n    int32_t axes_q8[3][3];\n} pollux_ellipse_data_t;\n\n")
        f.write("typedef struct {\n    uint32_t bp_offset;\n    int32_t origin_q8[3];\n    int16_t normal_q14[3];\n    int16_t axis_u_q14[3];\n    int16_t axis_v_q14[3];\n    int32_t step_q8;\n    uint16_t color565;\n    uint8_t alpha;\n} pollux_volume_slice_t;\n\n")
        f.write("typedef struct {\n    uint16_t w, h;\n    int32_t x_q8, y_q8, z_q8;\n    int32_t scale_q8;\n    int32_t blend_pitch_min_q8, blend_pitch_max_q8;\n    int32_t deform_strength_q8;\n    pollux_volume_slice_t slices[2];\n} pollux_volume_pair_data_t;\n\n")
        f.write("typedef struct {\n    pollux_poly_data_t poly;\n    uint16_t layers;\n    int32_t spacing_q8;\n    int32_t deform_strength_q8;\n    pollux_postproc_blend_t blend;\n} pollux_postproc_data_t;\n\n")
        f.write("typedef struct {\n    uint16_t id;\n    pollux_prim_type_t type;\n    uint8_t  flags;\n    uint8_t  alpha;\n    uint16_t color565;\n    uint16_t border_color565;\n    int32_t  z_bias_q8;\n    int16_t  render_order;\n    union {\n        pollux_poly_data_t    poly;\n        pollux_bitmask_data_t bitmask;\n        pollux_ellipse_data_t ellipse;\n        pollux_volume_pair_data_t volume_pair;\n        pollux_postproc_data_t postproc;\n    } u;\n} pollux_prim_t;\n\n")
        f.write("typedef struct {\n    uint16_t draw_offset;\n    uint16_t draw_count;\n    uint16_t test_offset;\n    uint16_t test_count;\n    uint8_t  dynamic_sort;\n} pollux_view_cell_t;\n\n")
        f.write("typedef struct pollux_scene_t {\n    uint16_t bg565;\n    int32_t  world_scale_q8;\n    int32_t  default_pitch_q8;\n    int32_t  default_yaw_q8;\n    const pollux_tex_desc_t  *textures;\n    const uint16_t           *tex_pixels;\n    uint32_t                  texture_pixel_count;\n    const uint8_t            *tex_gray;\n    uint32_t                  texture_gray_count;\n    uint16_t                  texture_count;\n    const pollux_poly_vert_t *vertices;\n    const uint8_t            *bitplanes;\n    const pollux_prim_t      *primitives;\n    uint16_t                  primitive_count;\n    uint8_t                   has_view_table;\n    int32_t                   vt_pitch_min_q8, vt_pitch_max_q8;\n    int32_t                   vt_yaw_min_q8, vt_yaw_max_q8;\n    uint16_t                  vt_pitch_cells, vt_yaw_cells;\n    const pollux_view_cell_t *vt_cells;\n    const uint16_t           *vt_draw_indices;\n    const uint16_t           *vt_test_indices;\n} pollux_scene_t;\n\n")
        f.write("#endif // POLLUX_HYBRID_SCENE_TYPES_DEFINED\n\n")
        f.write("#ifndef POLLUX_SCENE_TYPES_ONLY\n\n")

        # Textures
        if tex_pixels_flat:
            f.write(f"static const uint16_t k_{prefix}_tex_pixels[{len(tex_pixels_flat)}] = {{\n")
            for i in range(0, len(tex_pixels_flat), 16):
                f.write("    " + ", ".join(f"0x{x:04X}" for x in tex_pixels_flat[i:i + 16]) + ",\n")
            f.write("};\n\n")
        else:
            f.write(f"static const uint16_t k_{prefix}_tex_pixels[1] = {{0}};\n\n")

        if tex_gray_flat:
            f.write(f"static const uint8_t k_{prefix}_tex_gray[{len(tex_gray_flat)}] = {{\n")
            for i in range(0, len(tex_gray_flat), 24):
                f.write("    " + ", ".join(f"{x}u" for x in tex_gray_flat[i:i + 24]) + ",\n")
            f.write("};\n\n")
        else:
            f.write(f"static const uint8_t k_{prefix}_tex_gray[1] = {{0}};\n\n")

        if tex_records:
            f.write(f"static const pollux_tex_desc_t k_{prefix}_textures[{len(tex_records)}] = {{\n")
            for tid, pixel_off, gray_off, w, h, channel in tex_records:
                f.write(f"    {{{pixel_off}u, {gray_off}u, {w}u, {h}u}}, // {tid} ({channel})\n")
            f.write("};\n\n")
        else:
            f.write(f"static const pollux_tex_desc_t k_{prefix}_textures[1] = {{{{0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u}}}};\n\n")

        # Vertices
        if verts_flat:
            f.write(f"static const pollux_poly_vert_t k_{prefix}_vertices[{len(verts_flat)}] = {{\n")
            for xq, yq, zq, uq, vq in verts_flat:
                f.write(f"    {{{xq}, {yq}, {zq}, {uq}, {vq}}},\n")
            f.write("};\n\n")
        else:
            f.write(f"static const pollux_poly_vert_t k_{prefix}_vertices[1] = {{{{0, 0, 0, 0, 0}}}};\n\n")

        # Bitplanes
        if bitplanes_flat:
            f.write(f"static const uint8_t k_{prefix}_bitplanes[{len(bitplanes_flat)}] = {{\n")
            for i in range(0, len(bitplanes_flat), 24):
                f.write("    " + ", ".join(f"0x{b:02X}" for b in bitplanes_flat[i:i + 24]) + ",\n")
            f.write("};\n\n")
        else:
            f.write(f"static const uint8_t k_{prefix}_bitplanes[1] = {{0}};\n\n")

        # Primitives
        f.write(f"static const pollux_prim_t k_{prefix}_primitives[{max(1, len(prim_records))}] = {{\n")
        for rec in prim_records:
            f.write("    {\n")
            f.write(f"        {rec['id']}u, {rec['type_enum']}, 0x{rec['flags']:02X}u, {rec['alpha']}u, 0x{rec['color565']:04X}u, 0x{rec['border_color565']:04X}u, {rec['z_bias_q8']}, {rec['render_order']},\n")
            if rec["type_enum"] == "POLLUX_PRIM_CONVEX_POLY":
                p = rec["poly"]
                f.write(f"        {{ .poly = {{{p['vert_offset']}u, {p['vert_count']}u, {p['tex_idx']}, {p['height_tex_idx']}, {p['alpha_tex_idx']}, {p['parallax_strength_q8']}, {p['parallax_max_offset_q16']}, {p['nx_q14']}, {p['ny_q14']}, {p['nz_q14']}, {p['shade_q8']}u}} }}\n")
            elif rec["type_enum"] == "POLLUX_PRIM_BITMASK_1BIT":
                b = rec["bitmask"]
                sc_str = ", ".join(f"0x{c:04X}u" for c in b["slice_colors"])
                sa_str = ", ".join(f"{a}u" for a in b["slice_alpha"])
                f.write(f"        {{ .bitmask = {{{b['mode']}, {b['view_axis']}u, {b['bp_offset']}u, {b['w']}u, {b['h']}u, {b['x_q8']}, {b['y_q8']}, {b['z_q8']}, {b['scale_q8']}, {b['fps_q8']}, {b['angle_min_q8']}, {b['angle_max_q8']}, {b['step_x_q8']}, {b['step_y_q8']}, {b['step_z_q8']}, {{{sc_str}}}, {{{sa_str}}}}} }}\n")
            elif rec["type_enum"] == "POLLUX_PRIM_ELLIPSE":
                e = rec["ellipse"]
                axes_str = ", ".join("{" + ", ".join(str(v) for v in axis) + "}" for axis in e["axes_q8"])
                f.write(f"        {{ .ellipse = {{{e['x_q8']}, {e['y_q8']}, {e['z_q8']}, {e['rx_q8']}, {e['ry_q8']}, {e['has_axes']}u, {{{axes_str}}}}} }}\n")
            elif rec["type_enum"] == "POLLUX_PRIM_VOLUME_PAIR":
                v = rec["volume_pair"]
                slices = []
                for sl in v["slices"]:
                    vectors = ["{" + ", ".join(str(x) for x in sl[key]) + "}" for key in ("origin", "normal", "axis_u", "axis_v")]
                    slices.append("{" + f"{sl['bp_offset']}u, {vectors[0]}, {vectors[1]}, {vectors[2]}, {vectors[3]}, {sl['step_q8']}, 0x{sl['color565']:04X}u, {sl['alpha']}u" + "}")
                f.write(f"        {{ .volume_pair = {{{v['w']}u, {v['h']}u, {v['x_q8']}, {v['y_q8']}, {v['z_q8']}, {v['scale_q8']}, {v['blend_min_q8']}, {v['blend_max_q8']}, {v['deform_q8']}, {{{', '.join(slices)}}}}} }}\n")
            else:
                p = rec["postproc"]
                q = p["poly"]
                poly = "{" + f"{q['vert_offset']}u, {q['vert_count']}u, {q['tex_idx']}, {q['height_tex_idx']}, {q['alpha_tex_idx']}, {q['parallax_strength_q8']}, {q['parallax_max_offset_q16']}, {q['nx_q14']}, {q['ny_q14']}, {q['nz_q14']}, {q['shade_q8']}u" + "}"
                f.write(f"        {{ .postproc = {{{poly}, {p['layers']}u, {p['spacing_q8']}, {p['deform_q8']}, {p['blend']}}} }}\n")
            f.write("    },\n")
        f.write("};\n\n")

        # View Table
        if vt_enabled and cell_records:
            if draw_indices_flat:
                f.write(f"static const uint16_t k_{prefix}_vt_draw[{len(draw_indices_flat)}] = {{\n")
                for i in range(0, len(draw_indices_flat), 24):
                    f.write("    " + ", ".join(f"{x}u" for x in draw_indices_flat[i:i + 24]) + ",\n")
                f.write("};\n\n")
            else:
                f.write(f"static const uint16_t k_{prefix}_vt_draw[1] = {{0}};\n\n")

            if test_indices_flat:
                f.write(f"static const uint16_t k_{prefix}_vt_test[{len(test_indices_flat)}] = {{\n")
                for i in range(0, len(test_indices_flat), 24):
                    f.write("    " + ", ".join(f"{x}u" for x in test_indices_flat[i:i + 24]) + ",\n")
                f.write("};\n\n")
            else:
                f.write(f"static const uint16_t k_{prefix}_vt_test[1] = {{0}};\n\n")

            f.write(f"static const pollux_view_cell_t k_{prefix}_vt_cells[{len(cell_records)}] = {{\n")
            for d_off, d_cnt, t_off, t_cnt, dyn in cell_records:
                f.write(f"    {{{d_off}u, {d_cnt}u, {t_off}u, {t_cnt}u, {dyn}u}},\n")
            f.write("};\n\n")
        else:
            f.write(f"static const uint16_t k_{prefix}_vt_draw[1] = {{0}};\n")
            f.write(f"static const uint16_t k_{prefix}_vt_test[1] = {{0}};\n")
            f.write(f"static const pollux_view_cell_t k_{prefix}_vt_cells[1] = {{{{0u, 0u, 0u, 0u, 0u}}}};\n\n")

        # Scene descriptor
        f.write(f"#define {up}_PRIMITIVE_COUNT {len(prim_records)}u\n")
        f.write(f"#define {up}_TEXTURE_COUNT {len(tex_records)}u\n")
        f.write(f"#define {up}_VERTEX_COUNT {len(verts_flat)}u\n")
        f.write(f"#define {up}_BITPLANE_BYTES {len(bitplanes_flat)}u\n")
        f.write(f"#define {up}_TEXTURE_PIXEL_COUNT {len(tex_pixels_flat)}u\n")
        f.write(f"#define {up}_TEXTURE_GRAY_COUNT {len(tex_gray_flat)}u\n")
        f.write(f"#define {up}_VIEW_CELL_COUNT {len(cell_records)}u\n\n")
        f.write(f"static const pollux_scene_t k_{prefix}_scene = {{\n")
        f.write(f"    0x{bg565:04X}u, {to_q8(world_scale)}, {to_q8(default_pitch)}, {to_q8(default_yaw)},\n")
        f.write(f"    k_{prefix}_textures, k_{prefix}_tex_pixels, {len(tex_pixels_flat)}u, k_{prefix}_tex_gray, {len(tex_gray_flat)}u, {len(tex_records)}u,\n")
        f.write(f"    k_{prefix}_vertices, k_{prefix}_bitplanes, k_{prefix}_primitives, {len(prim_records)}u,\n")
        f.write(f"    {1 if vt_enabled else 0}u, {to_q8(vt_p_min)}, {to_q8(vt_p_max)}, {to_q8(vt_y_min)}, {to_q8(vt_y_max)}, {vt_p_cells}u, {vt_y_cells}u,\n")
        f.write(f"    k_{prefix}_vt_cells, k_{prefix}_vt_draw, k_{prefix}_vt_test\n")
        f.write("};\n")
        f.write("#endif // POLLUX_SCENE_TYPES_ONLY\n")

    print(f"[OK] Compiled {yaml_path} -> {out_h_path} "
          f"(prims={len(prim_records)}, verts={len(verts_flat)}, tex={len(tex_records)}, "
          f"rgb565={len(tex_pixels_flat) * 2}B, gray={len(tex_gray_flat)}B, "
          f"bitplanes={len(bitplanes_flat)}B, vt_cells={len(cell_records)})")


def main():
    ap = argparse.ArgumentParser(description="Compile Pollux Hybrid YAML scene to static C header")
    ap.add_argument("input_yaml", help="Input .yaml scene file")
    ap.add_argument("-o", "--output", required=True, help="Output .h file path")
    ap.add_argument("--prefix", default="pollux_scene", help="C symbol prefix (default: pollux_scene)")
    ap.add_argument("--swap-rgb565", action="store_true", help="Byte-swap RGB565 for big-endian SPI/QSPI DMA")
    ap.add_argument("--bake-view-table", action="store_true", help="Accepted for CLI compatibility")
    args = ap.parse_args()
    compile_scene(args.input_yaml, args.output, args.prefix, args.swap_rgb565, args.bake_view_table)


if __name__ == "__main__":
    main()
