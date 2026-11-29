"""
Telemetry-log (.tlog) reader and MAVLink v1 / v2 frame parser.

A .tlog (as written by Mission Planner, QGroundControl, MAVProxy) is a
sequence of records:

    uint64 big-endian timestamp (microseconds since the Unix epoch)
    one raw MAVLink packet

MAVLink 1 packet (https://mavlink.io/en/guide/serialization.html):
    0xFE len seq sysid compid msgid payload[len] crc_lo crc_hi

MAVLink 2 packet:
    0xFD len incompat compat seq sysid compid msgid[3] payload[len]
    crc_lo crc_hi [signature 13 bytes if incompat & 0x01]

The checksum is CRC-16/MCRF4XX over every byte after the magic up to the
end of the payload, followed by the message's CRC_EXTRA byte.
"""

import struct

from mavlink_crc import x25crc

MAGIC_V1 = 0xFE
MAGIC_V2 = 0xFD
MAVLINK_IFLAG_SIGNED = 0x01

# Timestamps outside 2001..2128 are treated as "not a tlog timestamp".
_TS_MIN = 1_000_000_000 * 1_000_000
_TS_MAX = 5_000_000_000 * 1_000_000

CRC_OK = "ok"
CRC_BAD = "BAD"
CRC_UNKNOWN = "unknown msg"


class Frame:
    __slots__ = ("index", "offset", "timestamp", "version", "length",
                 "incompat", "compat", "seq", "sysid", "compid", "msgid",
                 "payload", "crc", "crc_status", "signature", "raw",
                 "msgdef", "_decoded")

    def __init__(self):
        self._decoded = None
        self.msgdef = None
        self.signature = None
        self.incompat = 0
        self.compat = 0

    @property
    def name(self):
        return self.msgdef.name if self.msgdef else "UNKNOWN_%d" % self.msgid

    def decode(self, dialect):
        if self._decoded is None:
            if self.msgdef is None:
                self._decoded = []
            else:
                self._decoded = self.msgdef.decode(self.payload,
                                                   v1=(self.version == 1))
        return self._decoded

    def summary(self, dialect, max_len=200):
        parts = []
        n = 0
        for f, v in self.decode(dialect):
            s = "%s=%s" % (f.name, format_value(v))
            parts.append(s)
            n += len(s) + 2
            if n > max_len:
                break
        s = ", ".join(parts)
        return s if len(s) <= max_len else s[:max_len - 3] + "..."


def format_value(v):
    if isinstance(v, float):
        return "%.7g" % v
    if isinstance(v, list):
        return "[" + ", ".join(format_value(x) for x in v) + "]"
    if isinstance(v, str):
        return repr(v)
    return str(v)


class ParseStats:
    def __init__(self):
        self.frames = 0
        self.v1 = 0
        self.v2 = 0
        self.signed = 0
        self.crc_errors = 0
        self.unknown = 0
        self.skipped_bytes = 0

    def __str__(self):
        return ("%d frames (v1: %d, v2: %d, signed: %d)  CRC errors: %d  "
                "unknown msg ids: %d  skipped bytes: %d" % (
                    self.frames, self.v1, self.v2, self.signed,
                    self.crc_errors, self.unknown, self.skipped_bytes))


def _try_frame(data, p, dialect):
    """Try to parse a MAVLink frame starting at data[p] (the magic byte).

    Returns a Frame (crc_status set) or None if it cannot be a frame
    (truncated / wrong magic)."""
    n = len(data)
    if p >= n:
        return None
    magic = data[p]
    fr = Frame()
    fr.offset = p
    if magic == MAGIC_V1:
        if p + 8 > n:
            return None
        ln = data[p + 1]
        end = p + 6 + ln + 2
        if end > n:
            return None
        fr.version = 1
        fr.length = ln
        fr.seq, fr.sysid, fr.compid, fr.msgid = data[p + 2], data[p + 3], data[p + 4], data[p + 5]
        hdr_end = p + 6
    elif magic == MAGIC_V2:
        if p + 12 > n:
            return None
        ln = data[p + 1]
        fr.incompat = data[p + 2]
        fr.compat = data[p + 3]
        if fr.incompat & ~MAVLINK_IFLAG_SIGNED:
            return None  # unsupported incompatibility flag -> not a frame we know
        end = p + 10 + ln + 2
        if fr.incompat & MAVLINK_IFLAG_SIGNED:
            end += 13
        if end > n:
            return None
        fr.version = 2
        fr.length = ln
        fr.seq, fr.sysid, fr.compid = data[p + 4], data[p + 5], data[p + 6]
        fr.msgid = data[p + 7] | (data[p + 8] << 8) | (data[p + 9] << 16)
        hdr_end = p + 10
    else:
        return None

    pay_end = hdr_end + fr.length
    fr.payload = bytes(data[hdr_end:pay_end])
    fr.crc = data[pay_end] | (data[pay_end + 1] << 8)
    if fr.version == 2 and fr.incompat & MAVLINK_IFLAG_SIGNED:
        sig = data[pay_end + 2:pay_end + 15]
        fr.signature = (sig[0],  # link id
                        int.from_bytes(sig[1:7], "little"),  # 10us since 2015
                        bytes(sig[7:13]))
    fr.raw = bytes(data[p:end])

    md = dialect.messages.get(fr.msgid)
    fr.msgdef = md
    if md is None:
        fr.crc_status = CRC_UNKNOWN
    else:
        c = x25crc(data[p + 1:pay_end])
        c.accumulate(bytes([md.crc_extra]))
        fr.crc_status = CRC_OK if c.crc == fr.crc else CRC_BAD
    return fr


def _plausible_ts(data, q):
    if q < 0 or q + 8 > len(data):
        return False
    ts = struct.unpack_from(">Q", data, q)[0]
    return _TS_MIN <= ts <= _TS_MAX


def _next_record_ok(data, end):
    """True if a new tlog record (timestamp + magic) begins at `end`."""
    if end == len(data):
        return True
    return (end + 8 < len(data) and data[end + 8] in (MAGIC_V1, MAGIC_V2)
            and _plausible_ts(data, end))


def parse_tlog(data, dialect, progress=None):
    """Parse a whole .tlog buffer. Returns (frames, stats).

    The reader walks the file record by record. When a record does not
    line up (corruption, a partially written record...), it resynchronises
    on the next magic byte that is preceded by a plausible timestamp."""
    frames = []
    stats = ParseStats()
    n = len(data)
    pos = 0
    last_report = 0
    while pos + 8 < n:
        fr = None
        if data[pos + 8] in (MAGIC_V1, MAGIC_V2) and _plausible_ts(data, pos):
            fr = _try_frame(data, pos + 8, dialect)
            if fr is not None and fr.crc_status != CRC_OK:
                # Accept unverifiable / bad frames only if the next record
                # lines up; otherwise this is probably a false sync.
                if not _next_record_ok(data, pos + 8 + len(fr.raw)):
                    fr = None
        if fr is None:
            # resync
            q = pos + 1
            while q + 8 < n:
                if data[q + 8] in (MAGIC_V1, MAGIC_V2) and _plausible_ts(data, q):
                    break
                q += 1
            else:
                stats.skipped_bytes += n - pos
                break
            stats.skipped_bytes += q - pos
            pos = q
            continue

        fr.timestamp = struct.unpack_from(">Q", data, pos)[0]
        fr.index = len(frames)
        frames.append(fr)
        stats.frames += 1
        if fr.version == 1:
            stats.v1 += 1
        else:
            stats.v2 += 1
        if fr.signature is not None:
            stats.signed += 1
        if fr.crc_status == CRC_BAD:
            stats.crc_errors += 1
        elif fr.crc_status == CRC_UNKNOWN:
            stats.unknown += 1
        pos += 8 + len(fr.raw)
        if progress and pos - last_report > 1 << 20:
            last_report = pos
            progress(pos, n)
    if progress:
        progress(n, n)
    return frames, stats


def parse_raw_stream(data, dialect):
    """Parse a raw MAVLink byte stream with no tlog timestamps
    (fallback for captures that are not real .tlog files)."""
    frames = []
    stats = ParseStats()
    p = 0
    n = len(data)
    while p < n:
        if data[p] in (MAGIC_V1, MAGIC_V2):
            fr = _try_frame(data, p, dialect)
            if fr is not None and fr.crc_status == CRC_OK:
                fr.timestamp = 0
                fr.index = len(frames)
                frames.append(fr)
                stats.frames += 1
                if fr.version == 1:
                    stats.v1 += 1
                else:
                    stats.v2 += 1
                if fr.signature is not None:
                    stats.signed += 1
                p += len(fr.raw)
                continue
        stats.skipped_bytes += 1
        p += 1
    return frames, stats


def parse_file(path, dialect, progress=None):
    with open(path, "rb") as f:
        data = f.read()
    frames, stats = parse_tlog(data, dialect, progress)
    if not frames and data:
        frames, stats = parse_raw_stream(data, dialect)
    return frames, stats
