"""One scan of an Ouster, as its library ouster-sdk assembles it, as the cloud that the ROS 2 driver would send. Shared by osf_reader.py (.osf files) and
packet_reader.py (bags with the sensor's raw packets). Development tool, not part of mscal; ouster-sdk is installed by the user, nothing of it is copied.

  - A column whose packet did not come is marked not valid; its time and its ranges are 0. No time, no point.
  - Fields are staggered: a column is one instant. Here every place goes where the ROS 2 driver puts it (destaggered, the library's own
    function), and takes along the time of the column it was measured in.
  - Points: the library gives them in os_sensor; the ROS 2 driver's default is os_lidar, for an OS1 half a turn about z and a few cm away.
"""
import copy
import sys
from typing import NamedTuple

import numpy as np

# As the ROS 2 driver names them in its clouds (point type original); any other field keeps the sensor's name, in small letters.
NAMES = {"RANGE": "range", "SIGNAL": "intensity", "REFLECTIVITY": "reflectivity", "NEAR_IR": "ambient"}
FRAMES = ("os_lidar", "os_sensor")


class OusterError(Exception):
    pass


class Scan(NamedTuple):
    stamp: int  # the time of its first valid column, on the sensor's clock [ns]; 0: there is none
    arrival: int  # when its last packet reached the computer that recorded it [ns]; 0: not known
    last_ns: int  # the time of its last column after the stamp
    cloud: object  # rows x columns with named fields, as lidar_writer.py takes it; None: not readable
    why: str  # why it is not readable


def library(pkgs, what, error=OusterError):
    """ouster.sdk, from the folder pkgs or from where Python finds it. what: what it is needed for."""
    if pkgs and pkgs not in sys.path:
        sys.path.append(pkgs)  # last: numpy and rosbags stay those that are there already
    try:
        import ouster.sdk  # noqa: PLC0415  (its folder is known only now)
        from ouster.sdk import core  # noqa: F401, PLC0415
    except ImportError as e:
        raise error(f"reading {what} needs ouster-sdk 2.x, and it cannot be loaded: {e}. Pass --ouster-pkgs <its folder> (it loads the "
                    "rosbags package too: --pkgs)") from e
    if ouster.sdk.__version__.split(".")[0] != "2":
        raise error(f"this reads {what} with ouster-sdk 2.x, not with {ouster.sdk.__version__}")
    return ouster.sdk


class Clouds:
    """What is the same for every scan of one sensor: its description (core.SensorInfo) and the frame of the points."""

    def __init__(self, core, info, frame=FRAMES[0]):
        self.info, self.frame, self._pixel = info, frame, core.FieldClass.PIXEL_FIELD
        shape = info.format
        self.rows, self.columns, self.per_packet = shape.pixels_per_column, shape.columns_per_frame, shape.columns_per_packet
        self.sweep_ns = 1e9 / info.fps if info.fps else 1e8
        # The place of each measurement in the cloud, from the library: which column was measured at (row, place)?
        measured = np.tile(np.arange(self.columns, dtype=np.uint32), (self.rows, 1))
        self._column = np.asarray(core.destagger(info, measured)).astype(np.intp)
        self._row = np.arange(self.rows)[:, None]
        self.to_body = np.array(info.sensor_to_body, float)
        self.mounted = not np.array_equal(self.to_body, np.eye(4))
        turned = copy.deepcopy(info)
        turned.sensor_to_body = np.eye(4)
        if frame == "os_lidar":
            turned.lidar_to_sensor_transform = np.eye(4)
        self._points = core.XYZLut(turned)
        self.dtype, self.not_written, self.outside = None, set(), 0

    def scan(self, head, whole=None, wanted=None):
        """A library's frame as a Scan; None when wanted(stamp, arrival) does not want it. whole(): (the frame with its fields, "") or
        (None, why it cannot be read), when head has the times only."""
        valid = (np.array(head.status) & 1).astype(bool)
        if not valid.any():
            return Scan(0, 0, 0, None, "none of its columns came")
        times = np.array(head.timestamp).astype(np.int64)
        first, last = np.flatnonzero(valid)[[0, -1]]
        stamp, arrival = int(times[first]), int(np.array(head.receive_timestamp)[last // self.per_packet])
        if wanted and not wanted(stamp, arrival):
            return None
        after = np.where(valid, times - stamp, 0)
        if after.min() < 0 or after.max() >= 2**32:  # t is written as uint32
            worst = after.min() if after.min() < 0 else after.max()
            return Scan(stamp, arrival, 0, None, f"one of its columns has a time {abs(worst) * 1e-6:.1f} ms {'before' if worst < 0 else 'after'} its first one")
        frame, why = whole() if whole else (head, "")
        if frame is None:
            return Scan(stamp, arrival, 0, None, why)
        return Scan(stamp, arrival, int(after.max()), self._cloud(frame, valid, after), "")

    def _cloud(self, frame, valid, after):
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
        return cloud[self._row, self._column]

    def about(self):
        """For sequence.json: which sensor, how it was set, and what of it is not in the dataset."""
        c = self.info.config
        return {"sensor": self.info.prod_line, "firmware": self.info.fw_rev, "profile": str(self.info.format.udp_profile_lidar), "mode": str(c.lidar_mode),
                "timestamp_mode": str(c.timestamp_mode), "nmea_leap_seconds": c.nmea_leap_seconds, "points_in_frame": self.frame,
                "sensor_to_body_not_applied": self.to_body.tolist() if self.mounted else None, "fields_not_written": sorted(self.not_written),
                "returns_without_a_time": self.outside}
