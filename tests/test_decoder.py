"""Self-test of the MAVLink decoder (no external dependencies)."""
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mavlink_crc import x25crc  # noqa: E402
from mavlink_defs import load_dialect  # noqa: E402
from tlog_parser import CRC_OK, parse_tlog  # noqa: E402

d = load_dialect("ardupilotmega")

# CRC_EXTRA values published in the generated MAVLink C headers
known = {"HEARTBEAT": 50, "SYS_STATUS": 124, "PARAM_VALUE": 220,
         "ATTITUDE": 39, "GLOBAL_POSITION_INT": 104, "COMMAND_LONG": 152,
         "STATUSTEXT": 83, "GPS_RAW_INT": 24, "RC_CHANNELS": 118}
for name, extra in known.items():
    got = d.messages_by_name[name].crc_extra
    assert got == extra, (name, got, extra)

# CRC-16/MCRF4XX check value
assert x25crc(b"123456789").crc == 0x6F91

ts = struct.pack(">Q", 1_779_000_000_000_000)
# MAVLink 1 HEARTBEAT from a GCS
v1 = bytes.fromhex("fe0904ffbe0000000000060800000391b1")
# MAVLink 2 SYS_STATUS, payload truncated to 31 bytes
v2 = bytes.fromhex("fd1f0000f44f0101" "0000" "2ffc31532f9c31522f9c3143ae010800"
                   "0b0000000000000000000000000062" "cf68")
garbage = b"\x00\x13\x37junk"
data = ts + v1 + garbage + ts + v2

frames, stats = parse_tlog(data, d)
assert len(frames) == 2, stats
hb, ss = frames
assert hb.version == 1 and hb.name == "HEARTBEAT" and hb.crc_status == CRC_OK
vals = {f.name: v for f, v in hb.decode(d)}
assert vals["type"] == 6 and vals["autopilot"] == 8 and vals["mavlink_version"] == 3
assert ss.version == 2 and ss.name == "SYS_STATUS" and ss.crc_status == CRC_OK
vals = {f.name: v for f, v in ss.decode(d)}
assert vals["battery_remaining"] == 98 and vals["load"] == 430
assert vals["onboard_control_sensors_health_extended"] == 0  # zero-filled
assert stats.skipped_bytes == len(garbage), stats.skipped_bytes
print("all decoder tests passed:", stats)
