"""Small .osf files for test_convert_osf.py, and the same scans as the ROS 2 driver would send them. The files are written by Ouster's own library
(ouster-sdk, installed by the user, see scripts/convert/osf_reader.py); nothing is stored.

The scene, the clocks and the truth of the extrinsic are those of ros2_lidar_bag.py. The points are calculated here with the formula of the
sensor's manual (Firmware User Manual, "Lidar Range to XYZ"), not with the library: a frame that is turned would show."""

import numpy as np
from ros2_lidar_bag import F32, LAYOUTS, R_IL, SWEEP_NS, T0, T_IL, U8, U16, U32, cast, pose

# What the converter writes for such a scan: the names of the driver's clouds, the sensor's own types (no offsets: a file has none).
LAYOUTS["osf"] = [(n, None, k) for n, k in (("x", F32), ("y", F32), ("z", F32), ("t", U32), ("ring", U16), ("range", U32), ("intensity", U16),
                                            ("reflectivity", U8), ("ambient", U16), ("flags", U8))]
ROWS, COLUMNS, PER_PACKET = 64, 512, 16
COLUMN_NS = np.arange(COLUMNS, dtype=np.int64) * SWEEP_NS // COLUMNS
LAST_NS = int(COLUMN_NS[-1])
WAY_NS = 1_000_000  # from a packet's last column to the computer


def sensor(core, profile="RNG19_RFL8_SIG16_NIR16"):
    """An OS1 with 64 rows as the library describes it by default (design values)."""
    info = core.LidarInfo.from_default(core.LidarMode._512x10)
    info.format.udp_profile_lidar = info.config.udp_profile_lidar = profile
    info.config.udp_port_lidar = 7502  # 0, the default, is a sensor that sends nothing: its profile then reads back as OFF
    info.config.lidar_mode = core.LidarMode._512x10
    info.config.timestamp_mode = core.TimestampMode.TIME_FROM_PTP_1588
    info.fw_rev = "v3.2.0"
    return info


def rays(info):
    """Where each measurement [row, column] starts and its direction, in os_lidar: a range r [m] is the point o + r d."""
    n = info.lidar_origin_to_beam_origin_mm * 1e-3
    turn = 2 * np.pi * (1 - np.arange(COLUMNS) / COLUMNS)
    az = turn - np.radians(np.array(info.beam_azimuth_angles))[:, None]
    el = np.radians(np.array(info.beam_altitude_angles))[:, None]
    d = np.stack([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.broadcast_to(np.sin(el), az.shape)], -1)
    arm = np.stack([np.cos(turn), np.sin(turn), 0 * turn], -1)
    return n * arm - n * d, d


def scene(info, count, seed=1, first_s=0.0, every=1):
    """Scans as the sensor measures them: [row, column], a column is one instant. About one place in ten has no return (range 0), and all in the rows
    that are not an every-th one. The second return of a place (*2) is that of the row above it."""
    rng, out, (o, d) = np.random.default_rng(seed), [], rays(info)
    for k in range(count):
        R, p = pose(first_s + (k * SWEEP_NS + COLUMN_NS) * 1e-9)
        r = np.zeros(d.shape[:2])
        r[::every] = cast(np.einsum("cij,rcj->rci", R, o[::every] @ R_IL.T + T_IL) + p, np.einsum("cij,rcj->rci", R @ R_IL, d[::every]))
        there = (rng.random(r.shape) > 0.1) & (r > 0)
        s = {"range": np.where(there, np.round((r + rng.normal(0, 0.01, r.shape)) * 1000), 0).astype(np.uint32),
             "signal": rng.integers(1, 60000, r.shape).astype(np.uint16), "reflectivity": rng.integers(0, 256, r.shape).astype(np.uint8),
             "near_ir": rng.integers(0, 65536, r.shape).astype(np.uint16), "flags": rng.integers(0, 2, r.shape).astype(np.uint8)}
        out.append({**s, **{k + "2": np.roll(v, 1, 0) for k, v in s.items()}, "valid": np.ones(COLUMNS, bool)})
    return out


def library_frame(core, info, s, k, start):
    """Scan s as the library holds it; start: the time of its first column on the sensor's clock [ns]. When the packets came is not in it."""
    f = core.LidarFrame(info)
    f.frame_id = k
    f.status[:] = s["valid"]
    f.measurement_id[:] = np.arange(COLUMNS)
    f.timestamp[:] = np.where(s["valid"], start + COLUMN_NS, 0)
    f.receive_timestamp[:] = 0
    for name in s:
        if name.upper() in f.fields:
            f.field(name.upper())[:] = np.where(s["valid"], s[name], 0)
    return f


def write_osf(core, osf, path, info, scans, zero=0, came_zero=0, change=None, block=0, first_s=0.0):
    """zero: host time [ns] at which the LiDAR's clock was 0; came_zero: the same of the computer that writes the file (None: it does not say when the
    packets came). change(k, frame) may alter what is written. block: bytes after which the library begins a new block (0: its own choice).
    Returns [(stamp, arrival)]: the time of the first column and of the last packet of each scan, as written before change()."""
    truth, at = [], -1
    with osf.Writer(path, info, [], block) as w:
        for k, s in enumerate(scans):
            start = T0 + round(first_s * 1e9) + k * SWEEP_NS
            f = library_frame(core, info, s, k, start - zero)
            packets = (np.arange(COLUMNS // PER_PACKET) + 1) * PER_PACKET * SWEEP_NS // COLUMNS
            f.receive_timestamp[:] = 0 if came_zero is None else np.where(s["valid"].reshape(-1, PER_PACKET).any(1), start - came_zero + packets + WAY_NS, 0)
            truth.append((int(f.timestamp[s["valid"]][0]), int(f.receive_timestamp[np.flatnonzero(s["valid"])[-1] // PER_PACKET])))
            if change:
                change(k, f)
            at = max(at + 1, truth[-1][1])  # its place in the file: the library wants it to grow
            w.save(0, f, at)
    return truth


def as_driver(info, s, frame="os_lidar"):
    """The scan as a cloud [row, place]: every row shifted to where the ROS 2 driver puts it, each point with its own column's time."""
    o, d = rays(info)
    r = s["range"][..., None] * 1e-3
    xyz = np.where(r > 0, o + r * d, 0)
    if frame == "os_sensor":
        to = np.array(info.lidar_to_sensor_transform)
        xyz = np.where(r > 0, xyz @ to[:3, :3].T + to[:3, 3] * 1e-3, 0)
    measured = (np.arange(COLUMNS)[None] - np.array(info.format.pixel_shift_by_row)[:, None]) % COLUMNS
    at = (np.arange(ROWS)[:, None], measured)
    out = {k: v[at] for k, v in s.items() if k != "valid"}
    out.update({k: xyz[..., i][at].astype(np.float32) for i, k in enumerate("xyz")})
    after = np.where(s["valid"], COLUMN_NS - COLUMN_NS[s["valid"]][0], 0)
    out.update(t=after[measured].astype(np.uint32), ring=np.broadcast_to(np.arange(ROWS, dtype=np.uint16)[:, None], (ROWS, COLUMNS)),
               intensity=out["signal"], ambient=out["near_ir"], hit=out["range"] > 0, xyz64=xyz[at])
    return out
