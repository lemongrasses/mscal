"""Reading the LiDAR of an Ouster .osf file for scripts/convert/rosbag2_camera_imu.py. Development tool, not part of mscal.

Needs Ouster's library ouster-sdk 2.x (pip). Its source is under the BSD 3-Clause licence, the pip wheel is also under Ouster's freeware EULA.
Whoever wants .osf files installs it, in a folder of its own; it is not part of mscal or its package, and nothing here is copied from it.

What an .osf holds and how the library reads it (its source, 2.0.0, github.com/ouster-lidar/ouster-sdk, read 2026-12-24):
  - Times: for each column the sensor's own; for each packet when it reached the computer that wrote the file, by that computer's clock (0 in
    files of older programs). The file does not say which computer that was, or whether its clock was set.
  - A column whose packet did not come is marked not valid; its time and its ranges are 0.
  - Fields are staggered: a column is one instant. Here every place goes where the ROS 2 driver puts it (destaggered, the library's own
    function), and takes along the time of the column it was measured in.
  - Points: the library gives them in os_sensor; the ROS 2 driver's default is os_lidar, for an OS1 half a turn about z and a few cm away.
  - Checksums are checked only when OUSTER_OSF_CRC is set; without it a changed byte gave wrong values and no word (tried 2026-12-24). With it, reading a
    stream ends at the first damaged block, with a warning. So the file is read block by block, and the scans of a block that is passed over are
    counted from the file's index. A file without its index (a recorder that was not stopped) is read by stream, up to the first such block.
  - A changed byte in the index made the library crash. So a file is opened in a process of its own first.
"""
import copy
import hashlib
import os
import subprocess
import sys
from typing import NamedTuple

import numpy as np

# As the ROS 2 driver names them in its clouds (point type original); any other field keeps the sensor's name, in small letters.
NAMES = {"RANGE": "range", "SIGNAL": "intensity", "REFLECTIVITY": "reflectivity", "NEAR_IR": "ambient"}
FRAMES = ("os_lidar", "os_sensor")
AGAIN = "Copy it again from where it was recorded, after the recording was stopped, or pass --damaged to read what is readable of it"


class OsfError(Exception):
    pass


class Scan(NamedTuple):
    stamp: int  # the time of its first valid column, on the sensor's clock [ns]; 0: there is none
    arrival: int  # when its last packet reached the computer that wrote the file [ns]; 0: not in the file
    last_ns: int  # the time of its last column after the stamp
    cloud: object  # rows x columns with named fields, as lidar_writer.py takes it; None: not readable
    why: str  # why it is not readable


class Osf:
    """One .osf with one LiDAR. A damaged one is refused with the reason, unless the caller asks for what is readable (`damaged`)."""

    def __init__(self, path, damaged=False, pkgs=None, frame=FRAMES[0]):
        if not os.path.isfile(path):
            raise OsfError(f"'{path}' is not a file")
        os.environ["OUSTER_OSF_CRC"] = "1"
        if pkgs and pkgs not in sys.path:
            sys.path.append(pkgs)  # last: numpy and rosbags stay those that are there already
        try:
            import ouster.sdk  # noqa: PLC0415  (its folder is known only now)
            from ouster.sdk import core, osf  # noqa: PLC0415
            from ouster.sdk._bindings.osf import StreamingInfo  # noqa: PLC0415
        except ImportError as e:
            raise OsfError(f"reading an .osf needs ouster-sdk 2.x, and it cannot be loaded: {e}. Pass --ouster-pkgs <its folder> (it loads the "
                           "rosbags package too: --pkgs)") from e
        self.version = ouster.sdk.__version__
        if self.version.split(".")[0] != "2":
            raise OsfError(f"this reads .osf files with ouster-sdk 2.x, not with {self.version}")
        trial = subprocess.run([sys.executable, "-I", "-c", "import sys; sys.path[:] = sys.argv[2:]\nfrom ouster.sdk import osf\n"
                                "osf.Reader(sys.argv[1], lambda *said: None)", path, *sys.path], capture_output=True, text=True)
        if trial.returncode < 0:
            raise OsfError(f"'{path}' is damaged in a way that makes ouster-sdk crash (signal {-trial.returncode}); it cannot be read")
        self.path, self.damaged, self.frame, self._pixel = path, damaged, frame, core.FieldClass.PIXEL_FIELD
        self._heard = []  # what the library says while it reads: its warnings are not errors
        try:
            self._reader = osf.Reader(path, lambda severity, text: self._heard.append((str(severity), text)))
            store = self._reader.meta_store
            sensors, streams, index = store.find(osf.LidarSensor), store.find(osf.LidarFrameStream), store.get(StreamingInfo)
        except Exception as e:  # noqa: BLE001  (the library's errors have no type of their own)
            raise OsfError(f"'{path}' cannot be opened: {e}") from e
        if any("ERROR" in severity for severity, _ in self._heard) or index is None:
            raise OsfError(f"'{path}' cannot be read: " + ("; ".join(text for _, text in self._heard) or "it has no index"))
        self.reasons = [text for _, text in self._heard if "schema version" not in text]  # what is damaged at the file itself
        self.notes = [text for _, text in self._heard if "schema version" in text]
        if self.reasons and not damaged:
            raise OsfError(f"'{path}' is damaged: {'; '.join(self.reasons)}. {AGAIN}")
        if len(sensors) != 1 or len(streams) != 1:
            raise OsfError(f"'{path}' has {len(sensors)} LiDARs with {len(streams)} streams of scans; a file with one is read"
                           + (f" ({', '.join(s.info.prod_line for s in sensors.values())})" if sensors else ""))
        ((stream, about),) = streams.items()
        self._stream = stream
        self._sensor = sensors[about.sensor_meta_id]
        self.info = self._sensor.info
        self._blocks = sorted((at, b.message_count) for at, b in index.chunks_info if b.stream_id == stream)
        self.count = sum(n for _, n in self._blocks)  # scans in the file, by its index
        times = [np.array(s.sensor_timestamps, np.int64) for i, s in index.stream_stats if i == stream]
        came = [np.array(s.receive_timestamps, np.int64) for i, s in index.stream_stats if i == stream]
        # The index has a time of each scan: of its last column on the sensor's clock, and of its last packet at the computer. Of the first and the last scan:
        self.stamps, self.arrivals = _span(times), _span(came)  # None: the index does not say

        shape = self.info.format
        self.rows, self.columns, self._per_packet = shape.pixels_per_column, shape.columns_per_frame, shape.columns_per_packet
        self.sweep_ns = 1e9 / self.info.fps if self.info.fps else 1e8
        # The place of each measurement in the cloud, from the library: which column was measured at (row, place)?
        measured = np.tile(np.arange(self.columns, dtype=np.uint32), (self.rows, 1))
        self._column = np.asarray(core.destagger(self.info, measured)).astype(np.intp)
        self._row = np.arange(self.rows)[:, None]
        self.to_body = np.array(self.info.sensor_to_body, float)
        self.mounted = not np.array_equal(self.to_body, np.eye(4))
        turned = copy.deepcopy(self.info)
        turned.sensor_to_body = np.eye(4)
        if frame == "os_lidar":
            turned.lidar_to_sensor_transform = np.eye(4)
        self._points = core.XYZLut(turned)
        self.dtype, self.not_written, self.outside, self.poses = None, set(), 0, False

    def scans(self, wanted=None):
        """Every scan in the order of the file, without those that wanted(stamp, arrival) does not want. One without a time goes with the one before it."""
        self.outside, here = 0, wanted is None
        try:
            for message, why in self._by_stream() if self.reasons else self._by_block():
                scan = Scan(0, 0, 0, None, why) if message is None else self._scan(message, wanted)
                here = scan is not None and (here or scan.stamp > 0)
                if here:
                    yield scan
        except (RuntimeError, ValueError, IndexError) as e:  # what the library's errors become
            raise OsfError(f"'{self.path}' cannot be read to its end: {e}") from e

    def _by_block(self):
        """(message, "") or (None, why) for each scan of the index."""
        at, places = 0, {offset: i for i, (offset, _) in enumerate(self._blocks)}

        def lost(blocks):
            for offset, n in blocks:
                what = f"a damaged block of the file (at byte {offset}, {n or 'an unknown number of'} scans)"
                if not self.damaged:
                    raise OsfError(f"'{self.path}' has {what}. {AGAIN}")
                yield from [(None, "it is in " + what)] * max(1, n)

        for block in self._reader.chunks():
            if block.offset in places:
                yield from lost(self._blocks[at:places[block.offset]])  # the library passes over a damaged one
                yield from ((message, "") for message in block)
                at = places[block.offset] + 1
        yield from lost(self._blocks[at:])

    def _by_stream(self):
        n = 0
        for n, message in enumerate(self._reader.messages([self._stream]), 1):
            yield message, ""
        yield from [(None, "it is in or after a damaged block of a file that has lost its index")] * (self.count - n)

    def _scan(self, message, wanted):
        self._heard.clear()
        head = message.decode([])  # the times only
        if head is None:
            return Scan(0, 0, 0, None, self._undecodable())
        valid = (np.array(head.status) & 1).astype(bool)
        if not valid.any():
            return Scan(0, 0, 0, None, "none of its columns came")
        times = np.array(head.timestamp).astype(np.int64)
        first, last = np.flatnonzero(valid)[[0, -1]]
        stamp, arrival = int(times[first]), int(np.array(head.receive_timestamp)[last // self._per_packet])
        if wanted and not wanted(stamp, arrival):
            return None
        after = np.where(valid, times - stamp, 0)
        if after.min() < 0 or after.max() >= 2**32:  # t is written as uint32
            worst = after.min() if after.min() < 0 else after.max()
            return Scan(stamp, arrival, 0, None, f"one of its columns has a time {abs(worst) * 1e-6:.1f} ms {'before' if worst < 0 else 'after'} its first one")
        frame = message.decode()
        if frame is None or self._heard:
            return Scan(stamp, arrival, 0, None, self._undecodable())
        ranges = np.array(frame.field("RANGE"))
        self.outside += int(np.count_nonzero(ranges[:, ~valid]))
        ranges[:, ~valid] = 0  # no time, no point
        fields = {}
        for name in frame.fields:
            if frame.field_class(name) == self._pixel:
                fields[NAMES.get(name, name.lower())] = ranges if name == "RANGE" else frame.field(name)
            else:
                self.not_written.add(name)
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("t", "<u4"), ("ring", "<u2")]
                         + [(n, a.dtype, a.shape[2:]) for n, a in fields.items()])
        cloud = np.zeros((self.rows, self.columns), dtype)
        xyz = np.asarray(self._points(ranges), float).reshape(self.rows, self.columns, 3)
        for i, axis in enumerate("xyz"):
            cloud[axis] = xyz[..., i]  # the library's double, rounded once
        cloud["t"], cloud["ring"] = after, self._row
        for n, a in fields.items():
            cloud[n] = a
        self.dtype = self.dtype or dtype
        self.poses = self.poses or not (np.asarray(frame.body_to_world) == np.eye(4)).all()  # the first scan's may all be 1
        return Scan(stamp, arrival, int(after.max()), cloud[self._row, self._column], "")

    def _undecodable(self):
        why = "the library cannot decode it" + (f": {'; '.join(text for _, text in self._heard)}" if self._heard else "")
        if not self.damaged:
            raise OsfError(f"'{self.path}': a scan cannot be read, {why}. Pass --damaged to read the others")
        return why

    def metadata(self):
        """The sensor's description as it is in the file (JSON)."""
        return self._sensor.metadata

    def about(self):
        """For sequence.json: which file and sensor, and what of it is not in the dataset."""
        with open(self.path, "rb") as f:
            f.seek(max(0, os.path.getsize(self.path) - 2**20))
            end = hashlib.sha256(f.read()).hexdigest()
        c = self.info.config
        return {"file": os.path.abspath(self.path), "bytes": os.path.getsize(self.path), "sha256_of_the_last_mib": end,
                "read_with": f"ouster-sdk {self.version}", "sensor": self.info.prod_line, "firmware": self.info.fw_rev,
                "profile": str(self.info.format.udp_profile_lidar), "mode": str(c.lidar_mode), "timestamp_mode": str(c.timestamp_mode),
                "nmea_leap_seconds": c.nmea_leap_seconds, "scans": self.count, "points_in_frame": self.frame,
                "sensor_to_body_not_applied": self.to_body.tolist() if self.mounted else None,
                "poses_not_used": self.poses, "fields_not_written": sorted(self.not_written), "returns_without_a_time": self.outside,
                "damaged": self.reasons, "library_said": self.notes}


def _span(times):
    return (int(times[0][0]), int(times[0][-1])) if times and len(times[0]) and times[0][0] > 0 and times[0][-1] > 0 else None
