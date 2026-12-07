#!/usr/bin/env python3
"""Read-only KiCad V3 PCB parser for the Drone Flight Controller 3D viewer."""

from __future__ import annotations

import math
from pathlib import Path
import re
import struct
from typing import Any

_TOKEN_RE = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+')


def _parse_sexpr(text: str) -> list[Any]:
    stack: list[list[Any]] = [[]]
    for tok in _TOKEN_RE.findall(text):
        if tok == "(":
            node: list[Any] = []
            stack[-1].append(node)
            stack.append(node)
        elif tok == ")":
            if len(stack) > 1:
                stack.pop()
        else:
            if tok.startswith('"') and tok.endswith('"'):
                tok = tok[1:-1].replace('\\"', '"').replace("\\n", "\n")
            stack[-1].append(tok)
    return stack[0][0] if stack[0] else []


def _find(node: list[Any], tag: str) -> list[Any] | None:
    for item in node[1:]:
        if isinstance(item, list) and item and item[0] == tag:
            return item
    return None


def _layer_of(node: list[Any]) -> str:
    sub = _find(node, "layer")
    return str(sub[1]) if sub and len(sub) > 1 else ""


def _stroke_width(node: list[Any], default: float = 0.15) -> float:
    st = _find(node, "stroke")
    if st:
        w = _find(st, "width")
        if w and len(w) > 1:
            return float(w[1])
    w = _find(node, "width")
    if w and len(w) > 1:
        return float(w[1])
    return default


def _arc_points(
    sx: float, sy: float, mx: float, my: float, ex: float, ey: float, steps: int = 12
) -> list[tuple[float, float]]:
    """Sample a 3-point KiCad arc from start through mid to end."""
    ax, ay = sx, sy
    bx, by = mx, my
    cx, cy = ex, ey
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-9:
        return [(sx, sy), (ex, ey)]
    a2 = ax * ax + ay * ay
    b2 = bx * bx + by * by
    c2 = cx * cx + cy * cy
    ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
    uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)

    ang_s = math.atan2(sy - uy, sx - ux)
    ang_m = math.atan2(my - uy, mx - ux)
    ang_e = math.atan2(ey - uy, ex - ux)

    def _norm(a: float) -> float:
        return a % (2.0 * math.pi)

    ds_m = _norm(ang_m - ang_s)
    ds_e = _norm(ang_e - ang_s)
    if ds_m <= ds_e:
        sweep = ds_e
    else:
        sweep = ds_e - 2.0 * math.pi

    pts: list[tuple[float, float]] = []
    for i in range(steps + 1):
        a = ang_s + sweep * (i / steps)
        pts.append((ux + r * math.cos(a), uy + r * math.sin(a)))
    return pts


def _stitch_outline(segments: list[list[tuple[float, float]]]) -> list[tuple[float, float]]:
    if not segments:
        return []
    unused = [list(s) for s in segments]
    poly = unused.pop(0)
    while unused:
        tx, ty = poly[-1]
        best_idx = -1
        best_rev = False
        best_dist = 1e9
        for i, seg in enumerate(unused):
            d0 = math.hypot(seg[0][0] - tx, seg[0][1] - ty)
            if d0 < best_dist:
                best_dist = d0
                best_idx = i
                best_rev = False
            d1 = math.hypot(seg[-1][0] - tx, seg[-1][1] - ty)
            if d1 < best_dist:
                best_dist = d1
                best_idx = i
                best_rev = True
        if best_idx < 0 or best_dist > 1.0:
            break
        nxt = unused.pop(best_idx)
        if best_rev:
            nxt.reverse()
        poly.extend(nxt[1:])
    if len(poly) > 2 and math.hypot(poly[-1][0] - poly[0][0], poly[-1][1] - poly[0][1]) < 0.05:
        poly.pop()
    return poly


def _xform(fx: float, fy: float, fang_deg: float, lx: float, ly: float) -> tuple[float, float]:
    rad = math.radians(fang_deg)
    c, s = math.cos(rad), math.sin(rad)
    return fx + lx * c + ly * s, fy - lx * s + ly * c


def _classify_component(ref: str, val: str, fp: str) -> str:
    fpl = fp.lower()
    refl = ref.lower()
    vall = val.lower()
    if "esp32-s3" in fpl or "esp32" in vall:
        return "esp32"
    if "xt60" in fpl or "xt60" in vall:
        return "xt60"
    if "buzzer" in fpl or refl.startswith("bz"):
        return "buzzer"
    if "usb_c" in fpl or "usb-c" in refl:
        return "usbc"
    if "usd_card" in fpl or "502570" in fpl or "micro_sd" in vall:
        return "usd"
    if "bno055" in vall:
        return "bno055"
    if "dps368" in vall:
        return "dps368"
    if "sw_push" in fpl or refl.startswith("sw"):
        return "button"
    if "pinheader" in fpl:
        return "header"
    if "cp_radial" in fpl:
        return "cap_rad"
    if "to-92" in fpl:
        return "to92"
    if "led_" in fpl:
        return "led"
    if "fuse_" in fpl:
        return "fuse"
    if "d_sod" in fpl:
        return "diode"
    if "sot-23" in fpl or "sot-353" in fpl or "lga-" in fpl:
        return "ic"
    if "r_0805" in fpl:
        return "res"
    if "c_0805" in fpl:
        return "cap"
    return "smd"


def _collect_bbox(fp_node: list[Any]) -> tuple[float, float, float, float] | None:
    fab_pts: list[tuple[float, float]] = []
    crt_pts: list[tuple[float, float]] = []
    for sub in fp_node[2:]:
        if not isinstance(sub, list) or not sub or not str(sub[0]).startswith("fp_"):
            continue
        layer = _layer_of(sub)
        target = fab_pts if layer in ("F.Fab", "B.Fab") else crt_pts if layer in ("F.CrtYd", "B.CrtYd") else None
        if target is None:
            continue
        tag = sub[0]
        if tag in ("fp_line", "fp_rect"):
            for k in ("start", "end"):
                v = _find(sub, k)
                if v and len(v) >= 3:
                    target.append((float(v[1]), float(v[2])))
        elif tag == "fp_circle":
            c = _find(sub, "center")
            e = _find(sub, "end")
            if c and e:
                cx, cy = float(c[1]), float(c[2])
                r = math.hypot(float(e[1]) - cx, float(e[2]) - cy)
                target.extend([(cx - r, cy - r), (cx + r, cy + r)])
        elif tag == "fp_poly":
            pts = _find(sub, "pts")
            if pts:
                for p in pts[1:]:
                    if isinstance(p, list) and p and p[0] == "xy":
                        target.append((float(p[1]), float(p[2])))
    pts = fab_pts or crt_pts
    if not pts:
        return None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    return (minx + maxx) * 0.5, (miny + maxy) * 0.5, max(0.3, maxx - minx), max(0.3, maxy - miny)


def extract_board_v3(pcb_path: Path) -> dict[str, Any]:
    tree = _parse_sexpr(pcb_path.read_text(encoding="utf-8", errors="ignore"))

    edge_segs: list[list[tuple[float, float]]] = []
    tracks: dict[str, list[list[float]]] = {"F.Cu": [], "B.Cu": []}
    vias: list[list[float]] = []
    pads: dict[str, list[list[Any]]] = {"F.Cu": [], "B.Cu": []}
    silk_lines: dict[str, list[list[float]]] = {"F.SilkS": [], "B.SilkS": []}
    silk_polys: dict[str, list[list[list[float]]]] = {"F.SilkS": [], "B.SilkS": []}
    silk_circles: dict[str, list[list[float]]] = {"F.SilkS": [], "B.SilkS": []}
    silk_texts: dict[str, list[dict[str, Any]]] = {"F.SilkS": [], "B.SilkS": []}
    holes: list[dict[str, float]] = []
    components: list[dict[str, Any]] = []

    for node in tree:
        if not isinstance(node, list) or not node:
            continue
        tag = node[0]

        if tag == "gr_line":
            layer = _layer_of(node)
            s, e = _find(node, "start"), _find(node, "end")
            if not s or not e:
                continue
            sx, sy, ex, ey = float(s[1]), float(s[2]), float(e[1]), float(e[2])
            if layer == "Edge.Cuts":
                edge_segs.append([(sx, sy), (ex, ey)])
            elif layer in silk_lines:
                silk_lines[layer].append([sx, sy, ex, ey, _stroke_width(node, 0.12)])

        elif tag == "gr_arc":
            layer = _layer_of(node)
            s, m, e = _find(node, "start"), _find(node, "mid"), _find(node, "end")
            if not s or not m or not e:
                continue
            pts = _arc_points(float(s[1]), float(s[2]), float(m[1]), float(m[2]), float(e[1]), float(e[2]))
            if layer == "Edge.Cuts":
                edge_segs.append(pts)
            elif layer in silk_lines:
                w = _stroke_width(node, 0.12)
                for a, b in zip(pts, pts[1:]):
                    silk_lines[layer].append([a[0], a[1], b[0], b[1], w])

        elif tag == "gr_poly":
            layer = _layer_of(node)
            if layer in silk_polys:
                pnode = _find(node, "pts")
                if pnode:
                    poly = [[float(p[1]), float(p[2])] for p in pnode[1:] if isinstance(p, list) and p and p[0] == "xy"]
                    if len(poly) >= 3:
                        silk_polys[layer].append(poly)

        elif tag == "gr_text":
            layer = _layer_of(node)
            if layer in silk_texts and len(node) > 1:
                at = _find(node, "at")
                if at:
                    tx, ty = float(at[1]), float(at[2])
                    tang = float(at[3]) if len(at) > 3 else 0.0
                    size = 1.0
                    eff = _find(node, "effects")
                    if eff:
                        fnt = _find(eff, "font")
                        if fnt:
                            sz = _find(fnt, "size")
                            if sz and len(sz) > 1:
                                size = float(sz[1])
                    silk_texts[layer].append({
                        "text": str(node[1]),
                        "x": tx,
                        "y": ty,
                        "angle": tang,
                        "size": size,
                    })

        elif tag == "segment":
            layer = _layer_of(node)
            if layer in tracks:
                s, e, w = _find(node, "start"), _find(node, "end"), _find(node, "width")
                if s and e:
                    tracks[layer].append([
                        float(s[1]), float(s[2]), float(e[1]), float(e[2]),
                        float(w[1]) if w else 0.25,
                    ])

        elif tag == "arc":
            layer = _layer_of(node)
            if layer in tracks:
                s, m, e, w = _find(node, "start"), _find(node, "mid"), _find(node, "end"), _find(node, "width")
                if s and m and e:
                    pts = _arc_points(float(s[1]), float(s[2]), float(m[1]), float(m[2]), float(e[1]), float(e[2]), 8)
                    tw = float(w[1]) if w else 0.25
                    for a, b in zip(pts, pts[1:]):
                        tracks[layer].append([a[0], a[1], b[0], b[1], tw])

        elif tag == "via":
            at = _find(node, "at")
            sz = _find(node, "size")
            if at:
                vias.append([float(at[1]), float(at[2]), float(sz[1]) if sz else 0.6])

        elif tag == "footprint":
            fp_name = str(node[1]) if len(node) > 1 else ""
            layer = _layer_of(node) or "F.Cu"
            at = _find(node, "at")
            if not at:
                continue
            fx, fy = float(at[1]), float(at[2])
            fang = float(at[3]) if len(at) > 3 else 0.0

            ref = val = ""
            for sub in node[2:]:
                if isinstance(sub, list) and sub and sub[0] == "property" and len(sub) >= 3:
                    if sub[1] == "Reference":
                        ref = str(sub[2])
                        hide = any(isinstance(x, list) and x and x[0] == "hide" and str(x[1]) == "yes" for x in sub[3:])
                        tlayer = _layer_of(sub)
                        tat = _find(sub, "at")
                        if not hide and tlayer in silk_texts and tat and len(tat) >= 3 and ref:
                            gx, gy = _xform(fx, fy, fang, float(tat[1]), float(tat[2]))
                            tang = float(tat[3]) if len(tat) > 3 else 0.0
                            tsize = 0.8
                            eff = _find(sub, "effects")
                            if eff:
                                fnt = _find(eff, "font")
                                sz = _find(fnt, "size") if fnt else None
                                if sz and len(sz) > 1:
                                    tsize = float(sz[1])
                            silk_texts[tlayer].append({
                                "text": ref,
                                "x": gx,
                                "y": gy,
                                "angle": tang,
                                "size": tsize,
                            })
                    elif sub[1] == "Value":
                        val = str(sub[2])

            for sub in node[2:]:
                if not isinstance(sub, list) or not sub:
                    continue
                stag = sub[0]

                if stag == "pad":
                    pat = _find(sub, "at")
                    psz = _find(sub, "size")
                    players = _find(sub, "layers")
                    pdrill = _find(sub, "drill")
                    if pat and psz:
                        lx, ly = float(pat[1]), float(pat[2])
                        pang = float(pat[3]) if len(pat) > 3 else fang
                        gx, gy = _xform(fx, fy, fang, lx, ly)
                        pw, ph = float(psz[1]), float(psz[2])
                        pshape = str(sub[3]) if len(sub) > 3 else "rect"
                        lset = set(str(x) for x in players[1:]) if players else set()
                        on_f = "F.Cu" in lset or "*.Cu" in lset
                        on_b = "B.Cu" in lset or "*.Cu" in lset
                        if on_f:
                            pads["F.Cu"].append([gx, gy, pw, ph, pang, pshape])
                        if on_b:
                            pads["B.Cu"].append([gx, gy, pw, ph, pang, pshape])
                        if pdrill and len(pdrill) > 1:
                            dr = float(pdrill[1]) / 2.0 if pdrill[1] != "oval" else float(pdrill[2]) / 2.0
                            if dr >= 0.48:
                                holes.append({"x": gx, "y": gy, "r": dr})

                elif stag in ("fp_line", "fp_rect", "fp_circle", "fp_poly"):
                    slayer = _layer_of(sub)
                    if slayer not in silk_lines:
                        continue
                    sw = _stroke_width(sub, 0.12)
                    if stag == "fp_line":
                        s, e = _find(sub, "start"), _find(sub, "end")
                        if s and e:
                            x1, y1 = _xform(fx, fy, fang, float(s[1]), float(s[2]))
                            x2, y2 = _xform(fx, fy, fang, float(e[1]), float(e[2]))
                            silk_lines[slayer].append([x1, y1, x2, y2, sw])
                    elif stag == "fp_rect":
                        s, e = _find(sub, "start"), _find(sub, "end")
                        if s and e:
                            x0, y0, x1, y1 = float(s[1]), float(s[2]), float(e[1]), float(e[2])
                            pts = [_xform(fx, fy, fang, px, py) for px, py in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
                            for i in range(4):
                                a, b = pts[i], pts[(i + 1) % 4]
                                silk_lines[slayer].append([a[0], a[1], b[0], b[1], sw])
                    elif stag == "fp_circle":
                        c, e = _find(sub, "center"), _find(sub, "end")
                        if c and e:
                            cx0, cy0 = float(c[1]), float(c[2])
                            r = math.hypot(float(e[1]) - cx0, float(e[2]) - cy0)
                            gx, gy = _xform(fx, fy, fang, cx0, cy0)
                            silk_circles[slayer].append([gx, gy, r, sw])
                    elif stag == "fp_poly":
                        pnode = _find(sub, "pts")
                        if pnode:
                            poly = [list(_xform(fx, fy, fang, float(p[1]), float(p[2]))) for p in pnode[1:] if isinstance(p, list) and p and p[0] == "xy"]
                            if len(poly) >= 3:
                                silk_polys[slayer].append(poly)

            kind = _classify_component(ref, val, fp_name)
            if "mountinghole" in fp_name.lower() or "fiducial" in fp_name.lower() or "testpoint" in fp_name.lower() or "symbol_:" in fp_name.lower():
                continue
            bbox = _collect_bbox(node)
            if bbox is None:
                continue
            cx, cy, bw, bh = bbox
            components.append({
                "ref": ref,
                "val": val,
                "layer": layer,
                "x": fx,
                "y": fy,
                "angle": fang,
                "cx": cx,
                "cy": cy,
                "w": bw,
                "h": bh,
                "kind": kind,
            })

    outline = _stitch_outline(edge_segs)
    ox = [p[0] for p in outline]
    oy = [p[1] for p in outline]
    min_x, max_x = min(ox), max(ox)
    min_y, max_y = min(oy), max(oy)
    center_x = (min_x + max_x) * 0.5
    center_y = (min_y + max_y) * 0.5

    def _cx(x: float) -> float:
        return round(x - center_x, 4)

    def _cy(y: float) -> float:
        return round(y - center_y, 4)

    # Deduplicate overlapping holes so shape triangulation stays valid
    dedup_holes: list[dict[str, float]] = []
    for h in holes:
        hx, hy, hr = _cx(h["x"]), _cy(h["y"]), round(h["r"], 3)
        if not any(math.hypot(hx - e["x"], hy - e["y"]) < (hr + e["r"] + 0.05) for e in dedup_holes):
            dedup_holes.append({"x": hx, "y": hy, "r": hr})

    return {
        "board": {
            "width": round(max_x - min_x, 3),
            "height": round(max_y - min_y, 3),
            "thickness": 1.6,
            "outline": [[_cx(px), _cy(py)] for px, py in outline],
            "holes": dedup_holes,
        },
        "tracks_f": [[_cx(a), _cy(b), _cx(c), _cy(d), round(w, 3)] for a, b, c, d, w in tracks["F.Cu"]],
        "tracks_b": [[_cx(a), _cy(b), _cx(c), _cy(d), round(w, 3)] for a, b, c, d, w in tracks["B.Cu"]],
        "vias": [[_cx(vx), _cy(vy), round(vd, 3)] for vx, vy, vd in vias],
        "pads_f": [[_cx(px), _cy(py), round(pw, 3), round(ph, 3), round(pa, 2), ps] for px, py, pw, ph, pa, ps in pads["F.Cu"]],
        "pads_b": [[_cx(px), _cy(py), round(pw, 3), round(ph, 3), round(pa, 2), ps] for px, py, pw, ph, pa, ps in pads["B.Cu"]],
        "silk_f": {
            "lines": [[_cx(a), _cy(b), _cx(c), _cy(d), round(w, 3)] for a, b, c, d, w in silk_lines["F.SilkS"]],
            "polys": [[[_cx(px), _cy(py)] for px, py in poly] for poly in silk_polys["F.SilkS"]],
            "circles": [[_cx(x), _cy(y), round(r, 3), round(w, 3)] for x, y, r, w in silk_circles["F.SilkS"]],
            "texts": [{**t, "x": _cx(t["x"]), "y": _cy(t["y"])} for t in silk_texts["F.SilkS"]],
        },
        "silk_b": {
            "lines": [[_cx(a), _cy(b), _cx(c), _cy(d), round(w, 3)] for a, b, c, d, w in silk_lines["B.SilkS"]],
            "polys": [[[_cx(px), _cy(py)] for px, py in poly] for poly in silk_polys["B.SilkS"]],
            "circles": [[_cx(x), _cy(y), round(r, 3), round(w, 3)] for x, y, r, w in silk_circles["B.SilkS"]],
            "texts": [{**t, "x": _cx(t["x"]), "y": _cy(t["y"])} for t in silk_texts["B.SilkS"]],
        },
        "components": [
            {
                **c,
                "x": _cx(c["x"]),
                "y": _cy(c["y"]),
                "cx": round(c["cx"], 3),
                "cy": round(c["cy"], 3),
                "w": round(c["w"], 3),
                "h": round(c["h"], 3),
            }
            for c in components
        ],
    }


def _component_height(kind: str) -> float:
    return {
        "esp32": 2.4,
        "xt60": 14.0,
        "buzzer": 6.5,
        "usbc": 3.2,
        "usd": 1.85,
        "bno055": 1.0,
        "dps368": 0.9,
        "button": 1.6,
        "header": 8.5,
        "cap_rad": 11.0,
        "to92": 4.8,
        "led": 0.8,
        "fuse": 0.9,
        "diode": 1.0,
        "ic": 1.1,
        "res": 0.6,
        "cap": 0.8,
    }.get(kind, 0.8)


def _append_box_tris(
    tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]],
    cx: float,
    cy: float,
    cz: float,
    w: float,
    h: float,
    d: float,
    ang_deg: float,
) -> None:
    hx, hy, hz = w * 0.5, h * 0.5, d * 0.5
    rad = math.radians(ang_deg)
    c, s = math.cos(rad), math.sin(rad)

    def _pt(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        # Y-down PCB -> Z-up CAD: (x, -y, z)
        gx = cx + lx * c + ly * s
        gy = cy - lx * s + ly * c
        return (gx, -gy, cz + lz)

    v = [
        _pt(-hx, -hy, -hz), _pt(hx, -hy, -hz), _pt(hx, hy, -hz), _pt(-hx, hy, -hz),
        _pt(-hx, -hy, hz), _pt(hx, -hy, hz), _pt(hx, hy, hz), _pt(-hx, hy, hz),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),
        (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4),
        (1, 2, 6), (1, 6, 5),
        (2, 3, 7), (2, 7, 6),
        (3, 0, 4), (3, 4, 7),
    ]
    for a, b, cc in faces:
        tris.append((v[a], v[b], v[cc]))


def build_v3_stl_bytes(data: dict[str, Any]) -> bytes:
    """Build a compact binary STL of the V3 board and components (Z-up, mm)."""
    tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []
    b = data["board"]
    t = b["thickness"]
    pts = b["outline"]
    z0, z1 = -t * 0.5, t * 0.5
    # Extrude convex-ish rounded outline from centroid fan (sufficient for fallback STL)
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i][0], -pts[i][1]
        x1, y1 = pts[(i + 1) % n][0], -pts[(i + 1) % n][1]
        tris.append(((0.0, 0.0, z1), (x0, y0, z1), (x1, y1, z1)))
        tris.append(((0.0, 0.0, z0), (x1, y1, z0), (x0, y0, z0)))
        tris.append(((x0, y0, z0), (x1, y1, z0), (x1, y1, z1)))
        tris.append(((x0, y0, z0), (x1, y1, z1), (x0, y0, z1)))

    for c in data["components"]:
        ch = _component_height(c["kind"])
        gx, gy = _xform(c["x"], c["y"], c["angle"], c["cx"], c["cy"])
        cz = (t * 0.5 + ch * 0.5) if c["layer"] == "F.Cu" else (-t * 0.5 - ch * 0.5)
        _append_box_tris(tris, gx, gy, cz, c["w"], c["h"], ch, c["angle"])

    out = bytearray(84 + len(tris) * 50)
    out[:80] = b"Drone Flight Controller V3 (KiCad PCB)".ljust(80, b" ")
    struct.pack_into("<I", out, 80, len(tris))
    off = 84
    for p0, p1, p2 in tris:
        ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        nl = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
        struct.pack_into(
            "<12fH",
            out,
            off,
            nx / nl, ny / nl, nz / nl,
            p0[0], p0[1], p0[2],
            p1[0], p1[1], p1[2],
            p2[0], p2[1], p2[2],
            0,
        )
        off += 50
    return bytes(out)
