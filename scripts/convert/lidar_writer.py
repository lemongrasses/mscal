"""Writing LiDAR scans in mscal's ASL layout, for scripts/convert/rosbag2_camera_imu.py. Development tool, not part of mscal.
Knows nothing of bags: whatever reads a recording hands over one scan after the other as a numpy array with named fields.

    <stream>/data/<ns>.xyzit   float32 per point: x y z intensity t[s after the scan's time]; what mscal reads
    <stream>/points/<ns>.npy   the same points in the same order, a numpy structured array: `place` (index in the cloud as sent;
                               row = place // columns, column = place % columns), t [ns] as recorded, ring, and every other field in
                               its own type. mscal does not read it; scripts that need the rings or the exact times do.
    <stream>/points/faulty_<number of the message>.npy   scans not listed in data.csv

No point is changed. Left out are only the places without a return (x, y, z not finite, or all three 0: which of the two depends on the
version of the Ouster driver); they are counted. A scan is faulty, and kept out of data.csv, when its stamp does not come after the scan
before it, when the time of a point with a return is more than 1.5 sweeps (seen in a real Ouster recording: times that wrapped round in uint32), when more
points with a return have the time 0 than one column has (what today's driver writes for a time before the stamp, point_cloud_compose.h), when it
has no return at all, or when its bytes do not make up the cloud they announce. Nothing is repaired.
"""
import os

import numpy as np

DATATYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}  # sensor_msgs/PointField
SPAN = 1.5  # sweeps: no point of a scan is later than this
RESET_AFTER = 5  # so many scans in a row that go back: the clock was set back, not single scans
INCOMPLETE = 0.1  # a scan that lacks more than this share of its columns is named


class ScanError(Exception):
    pass


def cloud_array(m):
    """A sensor_msgs/PointCloud2 as a rows x columns array with its fields by name; a view, nothing is copied."""
    order = ">" if m.is_bigendian else "<"
    for f in m.fields:
        if f.datatype not in DATATYPES:
            raise ScanError(f"field {f.name} has the unknown type {f.datatype}")
    dtype = np.dtype({"names": [f.name for f in m.fields],
                      "formats": [(order + DATATYPES[f.datatype], (f.count,)) if f.count > 1 else order + DATATYPES[f.datatype] for f in m.fields],
                      "offsets": [f.offset for f in m.fields], "itemsize": m.point_step})
    need = m.row_step * (m.height - 1) + m.point_step * m.width if m.height and m.width else 0
    if len(m.data) < need or m.row_step < m.point_step * m.width:
        raise ScanError(f"{len(m.data)} bytes for {m.height} x {m.width} points of {m.point_step} bytes")
    if not need:
        return np.zeros((m.height, m.width), dtype)
    return np.ndarray((m.height, m.width), dtype, np.ascontiguousarray(m.data), 0, (m.row_step, m.point_step))


def field_problem(dtype, intensity, time_zero, no_ring):
    """Why a cloud with these fields cannot be written as asked, or "". Said before anything is written."""
    has = ", ".join(f"{n} ({dtype[n].name})" for n in dtype.names)
    if any(n not in dtype.names or dtype[n] != np.float32 for n in "xyz"):
        return f"no x, y, z as float32; the cloud's fields: {has}"
    if intensity != "none" and intensity not in dtype.names:
        return (f"no field '{intensity}' for the intensity; the cloud's fields: {has}. Pass --intensity-field NAME (the Ouster driver's "
                "point_type native calls it signal), or --intensity-field none to write 0 for every point")
    if ("t" not in dtype.names or dtype["t"].kind != "u" or dtype["t"].itemsize != 4) and not time_zero:
        return (f"no time for each point (t as uint32 ns); the cloud's fields: {has}. The motion during a scan could not be corrected. Record "
                "with the driver's point_type original or native, or pass --point-time-zero to write 0 for every point")
    if "ring" not in dtype.names and not no_ring:
        return (f"no ring for each point; the cloud's fields: {has}. Record with the driver's point_type original or native, or pass "
                "--no-ring to go on without")
    return ""


def last_time_ns(t, sweep_ns):
    """The time of the scan's last column after its stamp [ns], from the times of all its places that a scan can have; without times a
    whole sweep."""
    if t is None:
        return int(sweep_ns)
    t = t[t <= SPAN * sweep_ns]
    return int(t.max()) if t.size else 0


class LidarWriter:
    def __init__(self, folder, sweep_ns, intensity="intensity", time_zero=False):
        self.folder, self.sweep_ns, self.intensity = folder, sweep_ns, intensity
        self.limit_ns = SPAN * sweep_ns
        self.times = None if time_zero else "t"
        os.makedirs(os.path.join(folder, "data"))
        os.makedirs(os.path.join(folder, "points"))
        self.rows = []  # (time [ns], number of the message)
        self.faulty, self.incomplete = [], []
        self.received = self.points = self.no_return = 0
        self.sizes, self.fields = {}, None
        self.brightest = 0.0
        self._last = self._in_a_row = None

    def add(self, time_ns, cloud):
        """One scan at time_ns (its first column). Returns why it is faulty, or ""."""
        number = self.received
        self.received += 1
        rows, columns = cloud.shape
        self.sizes[(rows, columns)] = self.sizes.get((rows, columns), 0) + 1
        a = cloud.reshape(-1)
        names = a.dtype.names
        self.fields = {n: a.dtype[n].name for n in names}
        xyz = np.stack([a[k] for k in "xyz"], 1).astype("<f4", copy=False)
        hit = np.isfinite(xyz).all(1) & (xyz != 0).any(1)
        place = np.flatnonzero(hit)
        t = a["t"][place] if self.times and "t" in names else None
        side = np.empty(len(place), [("place", "<u4")] + [(n, a.dtype[n].newbyteorder("<")) if a.dtype[n].shape == () else
                                                          (n, a.dtype[n].base.newbyteorder("<"), a.dtype[n].shape)
                                                          for n in names if n not in ("x", "y", "z")])
        side["place"] = place
        for n in side.dtype.names[1:]:
            side[n] = a[n][place]
        self.no_return += len(a) - len(place)

        why = ""
        if self._last is not None and time_ns <= self._last:
            why = f"its stamp is {(self._last - time_ns) * 1e-6:.3f} ms before the scan before it" if time_ns < self._last else "it repeats the stamp of the scan before it"
        elif t is not None and len(t) and int(t.max()) > self.limit_ns:
            why = f"its point times reach {int(t.max()) * 1e-6:.1f} ms, and a sweep takes {self.sweep_ns * 1e-6:.1f} ms"
        elif t is not None and int((t == 0).sum()) > rows:
            why = f"{int((t == 0).sum())} points have the time 0, and one column has {rows}"
        elif not len(place):
            why = "it has no return"
        back = self._last is not None and time_ns <= self._last
        self._in_a_row = (self._in_a_row or 0) + 1 if back else 0
        if self._in_a_row >= RESET_AFTER:
            raise ScanError(f"the stamps of {RESET_AFTER} scans in a row are not after the ones before them: the clock was set back "
                            f"(scan {number}). Convert the parts before and after it one by one (--start, --duration)")
        if why:
            self.fault(number, time_ns, why)
            np.save(os.path.join(self.folder, "points", f"faulty_{number:06d}.npy"), side)
            return why
        self._last = time_ns
        rec = np.empty((len(place), 5), "<f4")
        rec[:, :3] = xyz[place]
        rec[:, 3] = a[self.intensity][place] if self.intensity != "none" else 0
        rec[:, 4] = t.astype(np.float64) * 1e-9 if t is not None else 0
        if len(rec):
            self.brightest = max(self.brightest, float(np.abs(rec[:, 3]).max()))
        rec.tofile(os.path.join(self.folder, "data", f"{number}.part"))
        np.save(os.path.join(self.folder, "points", f"{number}.part.npy"), side)
        self.points += len(place)
        self.rows.append((time_ns, number))
        if self.times and "t" in names and rows > 1:
            # A column whose packet did not come has no return, and t = 0 (one column has that rightly) or, from an older driver,
            # what was left there of the scan before: a time no scan can have.
            missing = float(((cloud["t"] == 0) | (cloud["t"] > self.limit_ns)).mean()) - 1 / columns
            if missing > INCOMPLETE:
                self.incomplete.append({"message": number, "stamp_ns": time_ns, "missing_share": round(missing, 3)})
        return ""

    def fault(self, number, time_ns, why):
        self.faulty.append({"message": number, "stamp_ns": time_ns, "why": why})

    def unreadable(self, time_ns, why):
        self.fault(self.received, time_ns, why)
        self.received += 1

    def finish(self, shift_ns):
        """Names the files by their time + shift_ns and writes data.csv. Returns the times."""
        out = []
        with open(os.path.join(self.folder, "data.csv"), "w") as f:
            f.write("#timestamp [ns],filename\n")
            for t, number in self.rows:
                name = str(t + shift_ns)
                os.rename(os.path.join(self.folder, "data", f"{number}.part"), os.path.join(self.folder, "data", name + ".xyzit"))
                os.rename(os.path.join(self.folder, "points", f"{number}.part.npy"), os.path.join(self.folder, "points", name + ".npy"))
                f.write(f"{name},{name}.xyzit\n")
                out.append(t + shift_ns)
        return out

    def info(self):
        rows, columns = max(self.sizes, key=self.sizes.get)
        return {"received": self.received, "rows": rows, "columns": columns, "points": self.points, "places_without_return": self.no_return,
                "sweep_ms": round(self.sweep_ns * 1e-6, 3), "fields": self.fields,
                "point_time": "field t (uint32 ns from the scan's stamp)" if self.times and "t" in self.fields else "none (0 for every point, --point-time-zero)",
                "ring": "field ring, in points/" if "ring" in self.fields else "none (--no-ring)",
                "intensity": f"field {self.intensity}" if self.intensity != "none" else "none (0 for every point, --intensity-field none)",
                "faulty_scans": self.faulty, "incomplete_scans": self.incomplete}
