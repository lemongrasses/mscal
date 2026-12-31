"""Reading the LiDAR of an Ouster .osf file for scripts/convert/rosbag2_camera_imu.py. Development tool, not part of mscal.

Needs Ouster's library ouster-sdk 2.x (pip). Its source is under the BSD 3-Clause licence, the pip wheel is also under Ouster's freeware EULA.
Whoever wants .osf files installs it, in a folder of its own; it is not part of mscal or its package, and nothing here is copied from it.

What an .osf holds and how the library reads it (its source, 2.0.0, github.com/ouster-lidar/ouster-sdk, read 2026-12-24):
  - Times: for each column the sensor's own; for each packet when it reached the computer that wrote the file, by that computer's clock (0 in
    files of older programs). The file does not say which computer that was, or whether its clock was set.
  - What a scan is, and how it becomes a cloud: ouster_scan.py.
  - Checksums are checked only when OUSTER_OSF_CRC is set; without it a changed byte gave wrong values and no word (tried 2026-12-24). With it, reading a
    stream ends at the first damaged block, with a warning. So the file is read block by block, and the scans of a block that is passed over are
    counted from the file's index. A file without its index (a recorder that was not stopped) is read by stream, up to the first such block.
  - A changed byte in the index made the library crash. So a file is opened in a process of its own first.
"""
import hashlib
import os
import subprocess
import sys
import numpy as np
from ouster_scan import FRAMES, Clouds, OusterError, Scan, library

AGAIN = "Copy it again from where it was recorded, after the recording was stopped, or pass --damaged to read what is readable of it"


class OsfError(OusterError):
    pass


class Osf:
    """One .osf with one LiDAR. A damaged one is refused with the reason, unless the caller asks for what is readable (`damaged`)."""

    def __init__(self, path, damaged=False, pkgs=None, frame=FRAMES[0]):
        if not os.path.isfile(path):
            raise OsfError(f"'{path}' is not a file")
        os.environ["OUSTER_OSF_CRC"] = "1"
        self.version = library(pkgs, "an .osf", OsfError).__version__
        from ouster.sdk import core, osf  # noqa: PLC0415  (its folder is known only now)
        from ouster.sdk._bindings.osf import StreamingInfo  # noqa: PLC0415

        trial = subprocess.run([sys.executable, "-I", "-c", "import sys; sys.path[:] = sys.argv[2:]\nfrom ouster.sdk import osf\n"
                                "osf.Reader(sys.argv[1], lambda *said: None)", path, *sys.path], capture_output=True, text=True)
        if trial.returncode < 0:
            raise OsfError(f"'{path}' is damaged in a way that makes ouster-sdk crash (signal {-trial.returncode}); it cannot be read")
        self.path, self.damaged = path, damaged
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

        self.of, self.poses = Clouds(core, self.info, frame), False

    def scans(self, wanted=None):
        """Every scan in the order of the file, without those that wanted(stamp, arrival) does not want. One without a time goes with the one before it."""
        self.of.outside, here = 0, wanted is None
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
        return self.of.scan(head, lambda: self._whole(message), wanted)

    def _whole(self, message):
        frame = message.decode()
        if frame is None or self._heard:
            return None, self._undecodable()
        self.poses = self.poses or not (np.asarray(frame.body_to_world) == np.eye(4)).all()  # the first scan's may all be 1
        return frame, ""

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
        return {"file": os.path.abspath(self.path), "bytes": os.path.getsize(self.path), "sha256_of_the_last_mib": end,
                "read_with": f"ouster-sdk {self.version}", "scans": self.count, "poses_not_used": self.poses, **self.of.about(),
                "damaged": self.reasons, "library_said": self.notes}


def _span(times):
    return (int(times[0][0]), int(times[0][-1])) if times and len(times[0]) and times[0][0] > 0 and times[0][-1] > 0 else None
