#!/usr/bin/env python3
"""
PrizeClaw3D Optical Bench Residual Audit Tool (Issue #55 / v1.1.3).

Decomposes perceived off-axis stretching into 4 orthogonal stages directly from
raw JSONL traces (`.jsonl`, `.jsonl.txt`, `.jsonl.gz`) and optional calibration images:
  Stage A: Static display / viewport / Kooima projection matrix exactness (mm on glass)
  Stage B: Front-camera intrinsics, X/Y aspect, and radial lens distortion (k1) via vis/gyro radial bins
  Stage C: Metric depth scale (raw_z vs 0.22m clamp rate, IPD span, depth-stretch factor)
  Stage D: Viewing obliquity distribution & monoscopic binocular half-IPD parallax conflict

Usage:
  python3 scripts/audit_optical_bench.py trace <path_to_trace.jsonl[.txt|.gz]> [--gt-distance-cm 35]
  python3 scripts/audit_optical_bench.py calibrate <glob_of_chessboard_images> --cols 9 --rows 6 --square-mm 20
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def open_trace(path: Path):
    if path.suffix == ".gz":
        return gzip.open(path, "rt", encoding="utf-8", errors="replace")
    return open(path, "r", encoding="utf-8", errors="replace")


def percentile(values: List[float], p: float) -> float:
    if not values:
        return float("nan")
    s = sorted(values)
    k = (len(s) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return s[int(k)]
    return s[f] * (c - k) + s[c] * (k - f)


def kooima_proj_diag(sw: float, sh: float, ex: float, ey: float, ez: float) -> Tuple[float, float, float, float]:
    """Returns exact theoretical Kooima [P0, P5, P8, P9] for physical eye (ex, ey, ez) and screen (sw, sh)."""
    ez_clamped = max(0.10, min(2.00, ez))
    p0 = 2.0 * ez_clamped / sw
    p5 = 2.0 * ez_clamped / sh
    p8 = -2.0 * ex / sw
    p9 = -2.0 * ey / sh
    return (p0, p5, p8, p9)


def project_cube_mm(sw: float, sh: float, ex: float, ey: float, ez: float, edge_m: float = 0.050) -> Dict[str, float]:
    """Projects a centered physical edge_m cube (front z=0, back z=-edge_m) onto OLED glass millimeters."""
    ez_c = max(0.10, min(2.00, ez))
    # Front face on z=0 always maps 1:1 to edge_m x edge_m on OLED glass.
    front_mm = edge_m * 1000.0
    # Back face at z = -edge_m scales by ez / (ez + edge_m) and shifts by edge_m * (ex, ey) / (ez + edge_m).
    denom = ez_c + edge_m
    scale_back = ez_c / denom
    back_mm = front_mm * scale_back
    shift_x_mm = (edge_m * ex / denom) * 1000.0
    shift_y_mm = (edge_m * ey / denom) * 1000.0
    return {
        "front_mm": front_mm,
        "back_mm": back_mm,
        "shift_x_mm": shift_x_mm,
        "shift_y_mm": shift_y_mm,
        "back_to_front_ratio": scale_back,
    }


def integrate_gyro_between(
    gyro_samples: List[Tuple[int, float, float, float]],
    t0_ns: int,
    t1_ns: int,
    start_hint: int = 0,
) -> Tuple[float, float, float, int]:
    """Trapezoidal angular displacement (dx, dy, dz in rad) over [t0_ns, t1_ns]."""
    n = len(gyro_samples)
    if n < 2 or t1_ns <= t0_ns:
        return (0.0, 0.0, 0.0, start_hint)
    i = max(0, min(start_hint, n - 1))
    while i < n and gyro_samples[i][0] < t0_ns:
        i += 1
    next_hint = max(0, i - 1)
    dx = dy = dz = 0.0
    prev_t = t0_ns
    if i == 0:
        prev_wx, prev_wy, prev_wz = gyro_samples[0][1], gyro_samples[0][2], gyro_samples[0][3]
    elif i < n:
        prev_wx, prev_wy, prev_wz = gyro_samples[i - 1][1], gyro_samples[i - 1][2], gyro_samples[i - 1][3]
    else:
        return (0.0, 0.0, 0.0, next_hint)

    while i < n and gyro_samples[i][0] <= t1_ns:
        t, wx, wy, wz = gyro_samples[i]
        dt = (t - prev_t) * 1e-9
        if 0.0 < dt < 0.05:
            dx += 0.5 * (prev_wx + wx) * dt
            dy += 0.5 * (prev_wy + wy) * dt
            dz += 0.5 * (prev_wz + wz) * dt
        prev_t, prev_wx, prev_wy, prev_wz = t, wx, wy, wz
        i += 1
    if prev_t < t1_ns:
        dt = (t1_ns - prev_t) * 1e-9
        if 0.0 < dt < 0.05:
            dx += prev_wx * dt
            dy += prev_wy * dt
            dz += prev_wz * dt
    return (dx, dy, dz, next_hint)


def audit_trace(path: Path, gt_distance_cm: Optional[float]) -> int:
    header: Optional[Dict[str, Any]] = None
    meta: Optional[Dict[str, Any]] = None
    gyro: List[Tuple[int, float, float, float]] = []
    cams: List[Dict[str, Any]] = []
    solves: List[Dict[str, Any]] = []
    renders: List[Dict[str, Any]] = []

    with open_trace(path) as f:
        for raw in f:
            line = raw.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                continue
            t = obj.get("type")
            if t == "header":
                header = obj
            elif t == "meta":
                meta = obj
            elif t == "gyro":
                gyro.append((int(obj["t"]), float(obj["wx"]), float(obj["wy"]), float(obj["wz"])))
            elif t == "cam":
                cams.append(obj)
            elif t == "solve":
                solves.append(obj)
            elif t == "render":
                renders.append(obj)

    gyro.sort(key=lambda g: g[0])
    print(f"=== PrizeClaw3D Optical Bench Residual Audit ===")
    print(f"File   : {path.name}")
    if header:
        print(
            f"Device : {header.get('mfr', '?')} {header.get('model', '?')} | app={header.get('app', '?')} "
            f"| optics={header.get('optics', '?')} | surf={header.get('surf_px')} | screen_mm={header.get('screen_mm')}"
        )
        print(
            f"Camera : active={header.get('active_arr')} phys_mm={header.get('phys_mm')} fl_mm={header.get('fl_mm')} "
            f"ana={header.get('ana_act')} cam_off_mm={header.get('cam_off_mm')} ({header.get('cam_off_src')})"
        )
        print(
            f"Header VIO: kfx={header.get('vio_kfx')} kfy={header.get('vio_kfy')} lag_ms={header.get('vio_lag_ms')}"
        )
    if not meta:
        print("[ERROR] Trace missing `meta` record; cannot run optical audit.")
        return 2

    sw = float(meta["sw"])
    sh = float(meta["sh"])
    fx = float(meta["fx"])
    fy = float(meta["fy"])
    cx = float(meta["cx"])
    cy = float(meta["cy"])
    iw = int(meta["iw"])
    ih = int(meta["ih"])
    cal = int(meta.get("cal", 0))
    mir = int(meta.get("mir", 0))
    x_sign = 1.0 if mir else -1.0
    print(
        f"Meta   : sw={sw*1000:.2f}mm sh={sh*1000:.2f}mm (aspect={sh/sw:.4f}) | "
        f"fx={fx:.2f} fy={fy:.2f} cx={cx:.1f} cy={cy:.1f} ({iw}x{ih}) cal={cal} oy={float(meta.get('oy', 0.0))*1000:.2f}mm"
    )
    print(f"Counts : gyro={len(gyro)} cam={len(cams)} solve={len(solves)} render={len(renders)}")

    # ------------------------------------------------------------------
    # Stage A: Static Display / Viewport / Kooima Projection Audit
    # ------------------------------------------------------------------
    print("\n--- [Stage A] Static Display, Viewport & Kooima Projection Exactness ---")
    vp_set = set()
    p_errs = []
    modes: Dict[str, int] = {}
    bench_frames = 0
    for r in renders:
        if r.get("bench"):
            bench_frames += 1
        m = str(r.get("mode", "LIVE"))
        modes[m] = modes.get(m, 0) + 1
        vp = r.get("vp")
        if vp and len(vp) == 2:
            vp_set.add((int(vp[0]), int(vp[1])))
        p = r.get("p")
        if p and len(p) == 4:
            exp_p = kooima_proj_diag(sw, sh, float(r["x"]), float(r["y"]), float(r["z"]))
            p_errs.append(max(abs(float(p[i]) - exp_p[i]) for i in range(4)))

    if header and header.get("surf_px") and len(header["surf_px"]) == 2:
        spx_w, spx_h = float(header["surf_px"][0]), float(header["surf_px"][1])
        px_aspect = spx_h / spx_w
        mm_aspect = sh / sw
        aspect_err_pct = abs(px_aspect / mm_aspect - 1.0) * 100.0
        print(f"Surface px aspect={px_aspect:.4f} vs screen_mm aspect={mm_aspect:.4f} -> aspect delta={aspect_err_pct:.2f}%")
    if vp_set:
        print(f"Observed render viewports: {sorted(vp_set)}")
    print(f"Bench mode frames: {bench_frames}/{len(renders)} | Eye modes: {modes}")
    if p_errs:
        print(f"Kooima P-matrix max residual vs analytical: {max(p_errs):.6f} (n={len(p_errs)}) -> {'PASS' if max(p_errs) < 1e-3 else 'FAIL'}")
    else:
        print("Kooima P-matrix inline check: legacy trace (no `p` field in render events; upgrade to v1.1.3 to log).")

    # ------------------------------------------------------------------
    # Stage B: Front-Camera Intrinsics, X/Y Aspect & Radial Lens Distortion (k1)
    # ------------------------------------------------------------------
    print("\n--- [Stage B] Front-Camera Intrinsics, X/Y Ratio & Radial Barrel Distortion (vis/gyro) ---")
    radial_bins: Dict[str, List[float]] = {"center (r<0.25)": [], "mid (0.25-0.45)": [], "edge (r>0.45)": []}
    axis_x_kf: List[float] = []
    axis_y_kf: List[float] = []
    half_diag = math.hypot(iw * 0.5, ih * 0.5)
    hint = 0
    prev_cam = None
    for c in cams:
        if int(c.get("face", 0)) != 1 or "li" not in c or "ri" not in c:
            prev_cam = None
            continue
        if prev_cam is not None:
            t0, t1 = int(prev_cam["t"]), int(c["t"])
            dt = (t1 - t0) * 1e-9
            if 0.025 <= dt <= 0.15:
                gx, gy, gz, hint = integrate_gyro_between(gyro, t0, t1, hint)
                g_ang = math.hypot(gx, gy)
                if g_ang >= 0.025:
                    u0 = 0.5 * (prev_cam["li"][0] + prev_cam["ri"][0]) * iw
                    v0 = 0.5 * (prev_cam["li"][1] + prev_cam["ri"][1]) * ih
                    u1 = 0.5 * (c["li"][0] + c["ri"][0]) * iw
                    v1 = 0.5 * (c["li"][1] + c["ri"][1]) * ih
                    rx0, ry0 = x_sign * (u0 - cx) / fx, -(v0 - cy) / fy
                    rx1, ry1 = x_sign * (u1 - cx) / fx, -(v1 - cy) / fy
                    drx, dry = rx1 - rx0, ry1 - ry0
                    # Small-angle optical-flow rotation expectation for camera rotating by (gx, gy):
                    # Phone pitch +gx moves face ray +ry; phone yaw +gy moves face ray -rx (standard right-handed).
                    v_mag = math.hypot(drx, dry)
                    if v_mag > 0.015:
                        kf_est = v_mag / g_ang
                        if 0.65 <= kf_est <= 1.85:
                            rmid = math.hypot(0.5 * (u0 + u1) - cx, 0.5 * (v0 + v1) - cy) / max(half_diag, 1.0)
                            if rmid < 0.25:
                                radial_bins["center (r<0.25)"].append(kf_est)
                            elif rmid < 0.45:
                                radial_bins["mid (0.25-0.45)"].append(kf_est)
                            else:
                                radial_bins["edge (r>0.45)"].append(kf_est)
                            if abs(gy) >= 0.025 and abs(drx) >= 0.015:
                                rx_k = abs(drx / gy)
                                if 0.65 <= rx_k <= 1.85:
                                    axis_x_kf.append(rx_k)
                            if abs(gx) >= 0.025 and abs(dry) >= 0.015:
                                ry_k = abs(dry / gx)
                                if 0.65 <= ry_k <= 1.85:
                                    axis_y_kf.append(ry_k)
        prev_cam = c

    for label, vals in radial_bins.items():
        if vals:
            print(f"  {label:18s}: n={len(vals):3d}  med_kf={statistics.median(vals):.3f}  p10={percentile(vals,10):.3f}  p90={percentile(vals,90):.3f}")
        else:
            print(f"  {label:18s}: n=  0  (need handheld tilt spanning this FOV ring)")
    if axis_x_kf and axis_y_kf:
        mx, my = statistics.median(axis_x_kf), statistics.median(axis_y_kf)
        asym_pct = abs(mx / my - 1.0) * 100.0
        print(f"  Axis kf split     : kf_X={mx:.3f} (n={len(axis_x_kf)}) vs kf_Y={my:.3f} (n={len(axis_y_kf)}) -> X/Y asymmetry={asym_pct:.1f}%")
    if radial_bins["center (r<0.25)"] and radial_bins["edge (r>0.45)"]:
        c_med = statistics.median(radial_bins["center (r<0.25)"])
        e_med = statistics.median(radial_bins["edge (r>0.45)"])
        rad_drop_pct = (e_med / c_med - 1.0) * 100.0
        print(f"  Radial distortion : edge/center delta = {rad_drop_pct:+.1f}% ({'STRONG BARREL/PINCUSHION DETECTED' if abs(rad_drop_pct) > 8.0 else 'moderate/low'})")

    # ------------------------------------------------------------------
    # Stage C: Metric Depth Scale (raw_z) & 0.22m Clamp Audit
    # ------------------------------------------------------------------
    print("\n--- [Stage C] Metric Depth Scale (raw_z) & 0.22m Clamp Audit ---")
    ipd_pxs = []
    for c in cams:
        if int(c.get("face", 0)) == 1 and "li" in c and "ri" in c:
            dx = (c["ri"][0] - c["li"][0]) * iw
            dy = (c["ri"][1] - c["li"][1]) * ih
            ipd_pxs.append(math.hypot(dx, dy))

    if solves:
        raw_zs = [float(s["raw_z"]) for s in solves]
        clmp_zs = [float(s["z"]) for s in solves]
        clmp_cnt = sum(1 for s in solves if int(s.get("clmp", 0)) != 0)
        kfs = [float(s["kf"]) for s in solves]
        vsrcs: Dict[str, int] = {}
        for s in solves:
            vs = str(s.get("vsrc", "?"))
            vsrcs[vs] = vsrcs.get(vs, 0) + 1
        clmp_pct = (clmp_cnt / len(solves)) * 100.0
        print(
            f"  Solved raw_z (m)  : min={min(raw_zs):.3f}  p10={percentile(raw_zs,10):.3f}  "
            f"p50={percentile(raw_zs,50):.3f}  p90={percentile(raw_zs,90):.3f}  max={max(raw_zs):.3f}"
        )
        print(f"  0.22m Clamp Rate  : {clmp_cnt}/{len(solves)} ({clmp_pct:.1f}%) {'<-- CRITICAL DEPTH CLAMP!' if clmp_pct > 5.0 else '(OK)'}")
        print(f"  Live VIO kf range : {min(kfs):.3f}..{max(kfs):.3f} (p50={percentile(kfs,50):.3f}) | sources={vsrcs}")
        z_med = percentile(raw_zs, 50)
    else:
        hdr_kf = float(header.get("vio_kfx", 1.0)) if header else 1.0
        if ipd_pxs:
            med_ipd = statistics.median(ipd_pxs)
            z_nom = 0.063 * fx / med_ipd
            z_kf = 0.063 * (fx * hdr_kf) / med_ipd
            print(f"  [Legacy trace without `solve` events] med_ipd_px={med_ipd:.1f} -> est raw_z_nom={z_nom:.3f}m, raw_z(kf={hdr_kf:.2f})={z_kf:.3f}m")
            z_med = z_kf
        else:
            z_med = float("nan")
        if renders:
            rzs = [float(r["z"]) for r in renders]
            floor_cnt = sum(1 for z in rzs if z <= 0.225)
            print(f"  Render z (m)      : min={min(rzs):.3f}  p50={percentile(rzs,50):.3f}  max={max(rzs):.3f} | <=0.225m: {floor_cnt}/{len(rzs)} ({100.0*floor_cnt/len(rzs):.1f}%)")

    if gt_distance_cm is not None and not math.isnan(z_med):
        gt_m = gt_distance_cm / 100.0
        ratio = z_med / gt_m
        stretch = gt_m / max(z_med, 1e-4)
        print(
            f"  Ground-Truth Check: GT={gt_m:.3f}m vs solved_p50={z_med:.3f}m -> ratio={ratio:.3f} "
            f"(apparent depth stretch={stretch:.2f}x; pass band 0.92..1.08)"
        )

    # ------------------------------------------------------------------
    # Stage D: Viewing Angles, 50mm Cube Projection & Binocular Conflict
    # ------------------------------------------------------------------
    print("\n--- [Stage D] Obliquity, 50mm Cube Glass Projection & Monoscopic Binocular Conflict ---")
    if renders:
        ang_x = [math.degrees(math.atan2(float(r["x"]), max(float(r["z"]), 1e-3))) for r in renders]
        ang_y = [math.degrees(math.atan2(float(r["y"]), max(float(r["z"]), 1e-3))) for r in renders]
        zs = [float(r["z"]) for r in renders]
        med_z = percentile(zs, 50)
        p95_ax = percentile([abs(a) for a in ang_x], 95)
        p95_ay = percentile([abs(a) for a in ang_y], 95)
        print(f"  angX (deg)        : min={min(ang_x):+.1f}  p50={percentile(ang_x,50):+.1f}  max={max(ang_x):+.1f}  (|angX| p95={p95_ax:.1f}°)")
        print(f"  angY (deg)        : min={min(ang_y):+.1f}  p50={percentile(ang_y,50):+.1f}  max={max(ang_y):+.1f}  (|angY| p95={p95_ay:.1f}°)")
        # 50mm calibration cube footprint at median z and p95 horizontal angle:
        ex_p95 = med_z * math.tan(math.radians(p95_ax))
        cube = project_cube_mm(sw, sh, ex_p95, 0.0, med_z, 0.050)
        half_ipd_shift_mm = (0.050 * 0.0315 / (med_z + 0.050)) * 1000.0
        print(
            f"  50mm Cube @p95 X  : front={cube['front_mm']:.1f}mm  back={cube['back_mm']:.1f}mm  "
            f"side_dx={cube['shift_x_mm']:.1f}mm  (back/front={cube['back_to_front_ratio']:.3f})"
        )
        print(
            f"  Binocular Conflict: at z={med_z*100:.1f}cm, each eye (±31.5mm off-cyclopean) sees ±{half_ipd_shift_mm:.2f}mm "
            f"lateral error on the 50mm back face"
        )
    return 0


def calibrate_chessboard(image_glob: str, cols: int, rows: int, square_mm: float) -> int:
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError:
        print("[ERROR] OpenCV (cv2) + NumPy are required for `calibrate` subcommand.", file=sys.stderr)
        return 2

    import glob

    paths = sorted(glob.glob(image_glob))
    if not paths:
        print(f"[ERROR] No images matched: {image_glob}", file=sys.stderr)
        return 2

    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    objpoints, imgpoints = [], []
    img_size = None

    for p in paths:
        img = cv2.imread(p)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
        if ok:
            term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)
            objpoints.append(objp)
            imgpoints.append(corners2)

    if len(objpoints) < 5 or img_size is None:
        print(f"[ERROR] Only {len(objpoints)} valid chessboard views found (need >= 5).", file=sys.stderr)
        return 2

    rms, mtx, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
    print(f"=== OpenCV Ground-Truth Front Camera Calibration ({len(objpoints)}/{len(paths)} views, {img_size[0]}x{img_size[1]}) ===")
    print(f"RMS reprojection error: {rms:.3f} px")
    print(f"fx={mtx[0,0]:.3f}  fy={mtx[1,1]:.3f}  cx={mtx[0,2]:.2f}  cy={mtx[1,2]:.2f}")
    print(f"dist [k1, k2, p1, p2, k3] = {[round(float(x), 5) for x in dist.ravel()[:5]]}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="PrizeClaw3D Optical Bench Residual Audit Tool")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_trace = sub.add_parser("trace", help="Audit a recorded JSONL/GZ trace across Stages A/B/C/D")
    p_trace.add_argument("trace_path", type=Path, help="Path to .jsonl, .jsonl.txt, or .jsonl.gz trace")
    p_trace.add_argument("--gt-distance-cm", type=float, default=None, help="Optional ruler-measured viewing distance in cm")

    p_cal = sub.add_parser("calibrate", help="Run OpenCV chessboard calibration on raw front-camera images")
    p_cal.add_argument("image_glob", type=str, help="Glob pattern of calibration photos")
    p_cal.add_argument("--cols", type=int, default=9, help="Inner corners horizontally")
    p_cal.add_argument("--rows", type=int, default=6, help="Inner corners vertically")
    p_cal.add_argument("--square-mm", type=float, default=20.0, help="Square edge size in mm")

    args = parser.parse_args()
    if args.cmd == "trace":
        return audit_trace(args.trace_path, args.gt_distance_cm)
    return calibrate_chessboard(args.image_glob, args.cols, args.rows, args.square_mm)


if __name__ == "__main__":
    raise SystemExit(main())
