"""Reading a ROS 2 bag for scripts/convert/rosbag2_camera_imu.py. Development tool, not part of mscal.

A whole bag is read with the `rosbags` package. One that was cut off is refused with the reason, unless the caller asks for what is
readable (`damaged`): then the storage files are read from their beginning, in the order they were written and without the index at their
end (sqlite3: the messages table by row; mcap: record by record, github.com/foxglove/mcap, website/docs/spec), up to the first place that
cannot be read. One message at a time is held in memory, of an mcap file one chunk.
"""
import glob
import hashlib
import os
import re
import sqlite3
import struct
from urllib.parse import quote


class BagError(Exception):
    pass


def _number(path):
    """rosbag2 counts the files of a split bag at the end of the name: _2 comes before _10."""
    m = re.search(r"_(\d+)\.(db3|mcap)$", path)
    return (int(m.group(1)) if m else -1, path)


def _counts(metadata):
    """{topic: messages} as the recorder counted them; a damaged bag may still have that."""
    from ruamel.yaml import YAML  # noqa: PLC0415  (rosbags brings it)

    with open(metadata) as f:
        info = YAML(typ="safe").load(f)["rosbag2_bagfile_information"]
    counts = {}
    for t in info["topics_with_message_count"]:
        name = t["topic_metadata"]["name"]
        counts[name] = counts.get(name, 0) + t["message_count"]
    return counts


def _cut_sqlite(path):
    """(bytes there, bytes its header names), or None when the file is as long as it says."""
    with open(path, "rb") as f:
        head = f.read(100)
    size = os.path.getsize(path)
    if len(head) < 100 or head[:16] != b"SQLite format 3\0":
        return size, None
    page = struct.unpack(">H", head[16:18])[0]
    should = (65536 if page == 1 else page) * struct.unpack(">I", head[28:32])[0]
    return (size, should) if size < should else None


class Bag:
    """topics: {topic: (message type, number of messages or None)}. damage: None, or what is known of it (after reading)."""

    def __init__(self, path, damaged=False):
        self.path, self.damaged = path, damaged
        self.metadata_sha256, self.damage, self._reader = None, None, None
        if not os.path.isdir(path):
            raise BagError(f"'{path}' is not a rosbag2 directory")
        self.files = sorted(glob.glob(os.path.join(path, "*.db3")) + glob.glob(os.path.join(path, "*.mcap")), key=_number)
        meta = os.path.join(path, "metadata.yaml")
        reasons = []
        if not os.path.exists(meta):
            if not self.files:
                raise BagError(f"'{path}' is not a rosbag2 directory (no metadata.yaml)")
            reasons.append("no metadata.yaml (the recorder writes it when it stops)")
        elif os.path.getsize(meta) == 0:
            reasons.append("metadata.yaml is empty")
        else:
            with open(meta, "rb") as f:
                self.metadata_sha256 = hashlib.sha256(f.read()).hexdigest()
        for f in self.files:
            if f.endswith(".db3") and (cut := _cut_sqlite(f)):
                reasons.append(f"{os.path.basename(f)} is cut off: {cut[0]} bytes"
                               + (f" of the {cut[1]} its header names" if cut[1] else ", and it does not begin like an sqlite3 file"))
            wal = f + "-wal"
            if os.path.exists(wal) and os.path.getsize(wal) > 0:
                reasons.append(f"{os.path.basename(wal)} is left over ({os.path.getsize(wal)} bytes): the recorder did not close the bag, "
                               "and the messages in there would not be read")
        counts = {}
        if self.metadata_sha256:
            from rosbags.rosbag2 import Reader  # noqa: PLC0415  (its folder is known only after --pkgs)

            try:
                counts = _counts(meta)
                r = Reader(path)
                r.open()
                self.topics = {c.topic: (c.msgtype, counts.get(c.topic)) for c in r.connections}
                self._reader = r
            except Exception as e:  # noqa: BLE001  (rosbags, apsw and yaml each have their own)
                reasons.append(f"it cannot be opened: {e}")
        if not damaged:
            if reasons:
                self.close()
                raise BagError("the bag is damaged: " + "; ".join(reasons) + ". Pass --damaged to read what is readable of it "
                               "(the dataset then says so)")
            return
        self.close()
        if not self.files:
            raise BagError(f"--damaged reads .db3 and .mcap files, and '{path}' has none (a compressed file cannot be read in part)")
        self.damage = {"reasons": reasons, "read_up_to": [], "missing_messages": None}
        self._known, self.topics = counts, {}
        for f in self.files:
            for topic, msgtype in self._raw_topics(f).items():
                self.topics.setdefault(topic, (msgtype, None))

    def close(self):
        if self._reader is not None:
            self._reader.close()
            self._reader = None

    def span(self):
        """Receive times of the first and the last message [ns]; None for a damaged bag."""
        return (self._reader.start_time, self._reader.end_time) if self._reader is not None else None

    def messages(self, topics, start=None):
        """(topic, message type, receive time [ns], bytes) in the order of the recording; `start`: from this receive time on."""
        if not self.damaged:
            try:
                conns = [c for c in self._reader.connections if c.topic in topics]
                for c, t, raw in self._reader.messages(connections=conns, start=start):
                    yield c.topic, c.msgtype, t, raw
            except Exception as e:  # noqa: BLE001
                raise BagError(f"the bag cannot be read to its end: {e}. Pass --damaged to read what is readable of it") from e
            return
        self.damage["read_up_to"] = []
        for f in self.files:
            source = self._sqlite(f, topics) if f.endswith(".db3") else self._mcap(f, topics)
            for topic, t, raw in source:
                if start is None or t >= start:
                    yield topic, self.topics[topic][0], t, _unpacked(raw)

    def finished(self, read):
        """After a reading of everything: {topic: messages read}. Says what is known to be missing."""
        if self.damage is not None and self._known:
            self.damage["missing_messages"] = {t: self._known[t] - n for t, n in read.items() if t in self._known}
        return self.damage

    def _ended(self, path, how):
        self.damage["read_up_to"].append(f"{os.path.basename(path)}: {how}")

    @staticmethod
    def _db(path):
        db = sqlite3.connect(f"file:{quote(os.path.abspath(path))}?mode=ro&immutable=1", uri=True)
        # sqlite refuses a file that is shorter than its header says before it reads a page of it, but not with this set (lockBtree in
        # its btree.c). Opened read-only: nothing is written.
        db.execute("PRAGMA writable_schema=ON")
        return db

    def _raw_topics(self, path):
        if path.endswith(".db3"):
            try:
                return {n: t for n, t in self._db(path).execute("SELECT name, type FROM topics")}
            except sqlite3.DatabaseError:
                return {}  # the file is passed over; messages() says so
        found = {}
        for _ in self._mcap(path, (), found):
            pass
        return found

    def _sqlite(self, path, topics):
        n = 0
        try:
            db = self._db(path)
            ids = {i: name for i, name in db.execute("SELECT id, name FROM topics") if name in topics}
            for topic_id, t, raw in db.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY id"):
                n += 1
                if topic_id in ids:
                    yield ids[topic_id], t, raw
            self._ended(path, f"read to its end, {n} messages")
        except sqlite3.DatabaseError as e:
            self._ended(path, f"{n} messages, then: {e}")

    def _mcap(self, path, topics, found=None):
        """found: only collect {topic: type} there. Chunks and records that are not whole end the reading."""
        from rosbags.rosbag2.storage_mcap import decompress  # noqa: PLC0415

        schemas, channels, n = {}, {}, 0

        def text(b, at):
            size = struct.unpack_from("<I", b, at)[0]
            return b[at + 4:at + 4 + size].decode(), at + 4 + size

        def records(b):
            at = 0
            while at < len(b):
                op, size = struct.unpack_from("<BQ", b, at)
                yield op, b[at + 9:at + 9 + size]
                at += 9 + size

        def handle(op, b):
            nonlocal n
            if op == 3:
                schemas[struct.unpack_from("<H", b)[0]] = text(b, 2)[0]
            elif op == 4:
                channel, schema = struct.unpack_from("<HH", b)
                channels[channel] = text(b, 4)[0]
                if found is not None:
                    found.setdefault(channels[channel], schemas.get(schema, "?"))
            elif op == 5:
                n += 1
                channel, _, t, _ = struct.unpack_from("<HIQQ", b)
                if channels.get(channel) in topics:
                    return channels[channel], t, b[22:]
            return None

        size = os.path.getsize(path)
        with open(path, "rb") as f:
            if f.read(8) != b"\x89MCAP0\r\n":
                self._ended(path, "does not begin like an mcap file")
                return
            while True:
                at = f.tell()
                head = f.read(9)
                if len(head) < 9 or at + 9 + struct.unpack("<BQ", head)[1] > size:
                    self._ended(path, f"{n} messages, then a record that is not whole at byte {at} of {size}")
                    return
                op, length = struct.unpack("<BQ", head)
                if op in (0, 2, 15):  # end of the data
                    self._ended(path, f"read to its end, {n} messages")
                    return
                body = f.read(length) if op in (3, 4, 5, 6) else f.seek(length, 1) and b""
                if op == 6:
                    raw_size, crc = struct.unpack_from("<QI", body, 16)
                    name, p = text(body, 28)
                    try:
                        inner = decompress(body[p + 8:], name, raw_size, crc)
                    except Exception as e:  # noqa: BLE001
                        self._ended(path, f"{n} messages, then a chunk that cannot be read at byte {at}: {e}")
                        return
                    for o, b in records(inner):
                        if (m := handle(o, b)) is not None:
                            yield m
                elif op in (3, 4, 5) and (m := handle(op, body)) is not None:
                    yield m


def _unpacked(raw):
    """A message of a bag with compression_mode "message"."""
    if bytes(raw[:4]) != b"\x28\xb5\x2f\xfd":
        return raw
    from rosbags.rosbag2.reader import zstd  # noqa: PLC0415

    return zstd.decompress(bytes(raw))
