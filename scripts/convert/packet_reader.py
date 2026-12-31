"""Reading the raw packets of an Ouster from a ROS 2 bag for scripts/convert/rosbag2_camera_imu.py: the topics lidar_packets and imu_packets of Ouster's
driver, recorded instead of its clouds. Development tool, not part of mscal. Needs ouster-sdk 2.x as osf_reader.py does; nothing of it is copied.

A recorder that writes packets has the sensor's own data, before the driver calculated anything:
  - The message (ouster_sensor_msgs/msg/PacketMsg: uint8[] buf) has no header. What the packets mean is in the sensor's metadata, a text on the topic
    beside them (std_msgs/String, <the same namespace>/metadata). Without it nothing can be read.
  - Times are the sensor's own, one for each column, whatever the driver would have made of them (TIME_FROM_ROS_TIME and ptp_utc_tai_offset are the
    driver's). Which clock they are of is the metadata's timestamp_mode.
  - A scan is put together from its packets by the library. What it is then: ouster_scan.py. Its stamp is the time of its first column that came. A
    recording begins and ends inside a scan, so the first and the last one mostly lack columns.
  - The sensor's own IMU: the library gives rad/s and m/s^2 for both forms of the packet (LEGACY: one sample, stamped by the gyro's time; ACCEL32_GYRO32_NMEA:
    several, each with its time). Its axes are os_imu; where that sits in the sensor is in the metadata, by the maker's drawing.
"""
import collections
import json
import struct
from types import SimpleNamespace

import numpy as np
from ouster_scan import FRAMES, Clouds, OusterError, library

PACKET_TYPE = "/PacketMsg"  # ouster_sensor_msgs/msg/PacketMsg, in older drivers ouster_ros/msg/PacketMsg
SHAPE = ("beam_intrinsics", "lidar_intrinsics", "lidar_data_format", "imu_intrinsics", "imu_data_format")  # of the metadata: what decoding rests on


def beside(topic):
    """The metadata's topic."""
    return topic.rsplit("/", 1)[0] + "/metadata"


def _bytes_of(raw):
    """buf of a PacketMsg (CDR: 4 bytes that name the byte order, the length, the bytes), or None."""
    if len(raw) < 8:
        return None
    n = struct.unpack_from("<I" if raw[1] & 1 else ">I", raw, 4)[0]
    return np.frombuffer(raw, np.uint8, n, 8) if n <= len(raw) - 8 else None


def _text_of(raw):
    """data of a std_msgs/String."""
    b = _bytes_of(raw)
    return "" if b is None else b.tobytes().rstrip(b"\0").decode(errors="replace")


def _message(stamp, frame, **fields):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp // 10**9, nanosec=stamp % 10**9), frame_id=frame), **fields)


class PacketBag:
    """A Bag (bag2_reader.py) whose packet topics give finished scans and single IMU samples. They look like messages with a header; a scan has `cloud`
    and `why` as a Scan has. Everything else goes through as it is."""

    def __init__(self, bag, lidars, imus, pkgs=None, frame=FRAMES[0]):
        self.bag, self.topics, self.metadata_sha256, self.frame = bag, bag.topics, bag.metadata_sha256, frame
        self.close, self.span = bag.close, bag.span
        self.version = library(pkgs, "an Ouster's packets").__version__
        from ouster.sdk import core  # noqa: PLC0415  (its folder is known only now)

        self._core, self.of, self.read = core, {}, {}
        for topic in (*lidars, *imus):
            info, restarts = self._sensor(topic)
            o = self.of[topic] = SimpleNamespace(kind="lidar" if topic in lidars else "imu", info=info, restarts=restarts, wrong=0)
            try:
                o.format = core.PacketFormat(info)
                o.clouds = Clouds(core, info, frame) if topic in lidars else None
            except RuntimeError as e:
                raise OusterError(f"{beside(topic)}: the sensor's description cannot be used: {e}") from e
            o.size = o.format.lidar_packet_size if o.clouds else o.format.imu_packet_size

    def _sensor(self, topic):
        """The sensor's description, and how often it was started again within the recording."""
        where = beside(topic)
        if not self.topics.get(where, ("",))[0].endswith("std_msgs/msg/String"):
            raise OusterError(f"{topic} has the sensor's packets, but the bag has no {where}: without the sensor's description they cannot be read. "
                              "Record that topic too")
        texts = [t for _, _, _, raw in self.bag.messages([where]) if (t := _text_of(raw))]
        shapes, starts = set(), []
        for text in texts:
            try:
                d = json.loads(text)
                shapes.add(json.dumps([d.get(k) for k in SHAPE], sort_keys=True))
                starts.append(d.get("sensor_info", {}).get("initialization_id"))
            except (ValueError, AttributeError) as e:
                raise OusterError(f"{where}: the sensor's description is not readable: {e}") from e
        if not texts:
            raise OusterError(f"{where} has no message: without the sensor's description {topic} cannot be read")
        if len(shapes) > 1:
            raise OusterError(f"{where}: the sensor was set differently within the recording, or two sensors share the topic; this is not read")
        try:
            return self._core.SensorInfo(texts[0]), sum(a != b for a, b in zip(starts, starts[1:]))
        except (RuntimeError, ValueError) as e:
            raise OusterError(f"{where}: ouster-sdk cannot use the sensor's description: {e}") from e

    def messages(self, topics, start=None):
        """As Bag.messages. A scan comes when its last packet has come, with that packet's receive time; every reading begins anew."""
        self.read, scans = {}, {}
        for topic in self.of:
            self.of[topic].wrong = 0
            if self.of[topic].clouds:
                self.of[topic].clouds.outside = 0
        for topic, msgtype, t_recv, raw in self.bag.messages(topics, start):
            if topic not in self.of:
                yield topic, msgtype, t_recv, raw
                continue
            self.read[topic] = self.read.get(topic, 0) + 1
            o, buf = self.of[topic], _bytes_of(raw)
            if buf is None or len(buf) != o.size:
                o.wrong += 1
                continue
            if o.clouds is None:
                yield from ((topic, msgtype, t_recv, m) for m in self._samples(o, buf))
            else:
                if topic not in scans:
                    scans[topic] = _Assembler(self._core, o)
                yield from ((topic, msgtype, s.arrival or t_recv, self._scan(s)) for s in scans[topic].add(buf, t_recv))
        for topic, a in scans.items():
            yield from ((topic, self.topics[topic][0], s.arrival, self._scan(s)) for s in a.rest())

    def _scan(self, s):
        return _message(s.stamp, self.frame, cloud=s.cloud, why=s.why)

    def _samples(self, o, buf):
        p = self._core.ImuPacket(o.format)
        p.buf[:] = buf
        w, a = np.asarray(p.gyro(), float), np.asarray(p.accel(), float)
        for i, (t, status) in enumerate(zip(np.asarray(p.timestamp()).tolist(), np.asarray(p.status()).tolist())):
            if status & 1:
                yield _message(t, "os_imu", angular_velocity=SimpleNamespace(x=w[i, 0], y=w[i, 1], z=w[i, 2]),
                               linear_acceleration=SimpleNamespace(x=a[i, 0], y=a[i, 1], z=a[i, 2]))

    def finished(self, read):
        return self.bag.finished({**read, **{t: self.read.get(t, 0) for t in self.of if t in read}})

    def about(self, topic):
        """For sequence.json."""
        o = self.of[topic]
        out = {"read_with": f"ouster-sdk {self.version}", "packets": self.read.get(topic, 0), "packets_of_a_wrong_size": o.wrong, "sensor_restarts": o.restarts}
        if o.clouds:
            return {**out, **o.clouds.about()}
        c = o.info.config
        return {**out, "sensor": o.info.prod_line, "firmware": o.info.fw_rev, "profile": str(o.info.format.udp_profile_imu), "timestamp_mode": str(c.timestamp_mode),
                "nmea_leap_seconds": c.nmea_leap_seconds, "imu_to_sensor_by_design_mm": np.array(o.info.imu_to_sensor_transform).tolist()}


class _Assembler:
    """Packets in the order they came -> scans. The library's batcher holds back a few packets of the next frame while packets of this one may still
    come; at the end of the recording it does not give them out, so they are kept here as well."""

    def __init__(self, core, o):
        self._core, self._o, self._given = core, o, None
        self._batch = core.FrameBatcher(o.info)
        self._frame = core.LidarFrame(o.info)
        self._late = collections.deque(maxlen=self._batch.get_max_cache_size())

    def _put(self, p):
        if self._batch.batch(p, self._frame):
            yield self._give()

    def _give(self):
        frame, self._frame = self._frame, self._core.LidarFrame(self._o.info)
        self._given = frame.frame_id
        return self._o.clouds.scan(frame)

    def _left(self):
        """The frame that was begun, if any of its columns came."""
        self._batch.finalize_frame(self._frame)
        if (np.array(self._frame.status) & 1).any():
            yield self._give()

    def add(self, buf, t_recv):
        p = self._core.LidarPacket(self._o.format)
        p.buf[:] = buf
        p.host_timestamp = t_recv
        self._late.append(p)
        yield from self._put(p)

    def rest(self):
        """What is left at the end of the recording."""
        before = self._given
        yield from self._left()
        held = [p for p in self._late if p.frame_id() not in (before, self._given)]
        self._batch = self._core.FrameBatcher(self._o.info)
        for p in held:
            yield from self._put(p)
        yield from self._left()
