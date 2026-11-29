# MAVLink TLog Viewer

A Windows and Linux desktop program that opens a MAVLink telemetry log
(`.tlog`, as written by Mission Planner, QGroundControl or MAVProxy),
decodes every MAVLink 1 and MAVLink 2 packet, and lets you browse them.

The packet decoding is written from scratch, following the
[MAVLink serialization spec](https://mavlink.io/en/guide/serialization.html).
It uses only the Python standard library, with no pymavlink and no generated code:

- **Framing:** v1 (`0xFE`) and v2 (`0xFD`) headers, 24-bit message IDs,
  incompat/compat flags, and the 13-byte signature block on signed packets.
- **Checksum:** CRC-16/MCRF4XX over the header and payload, plus each message's
  **CRC_EXTRA**. CRC_EXTRA is computed from the XML definitions, not read from a table.
- **Field reordering:** base fields are stable-sorted by type size, largest first.
  Extension fields go after them in XML order.
- **Payload truncation (v2):** trailing zero bytes are restored before unpacking.
  On v1 frames, extension fields are left out.
- **Enums and bitmasks:** values are shown with their names
  (for example `MAV_TYPE_QUADROTOR`, or `MAV_MODE_FLAG_A | MAV_MODE_FLAG_B`).
  ArduPilot `custom_mode` values are shown as flight-mode names.
- **Robust reading:** corrupt or partial records are skipped. The reader
  re-syncs on the next valid timestamp plus magic byte, and counts the skipped bytes.

Message definitions are loaded at runtime from `definitions/*.xml`.
`ardupilotmega` is the default and includes `common`. You can switch dialects
from the menu or with `--dialect`. To add a custom dialect, drop its XML file
into that folder.

## Features

- Message-type list with counts. Select one or more types to filter the table.
- Text search over message names and field values, plus SysID/CompID filters
  and a "CRC errors only" filter.
- A message table with time, seconds since start, MAVLink version,
  source system/component, sequence number, message ID, payload length,
  CRC status and a field summary.
- **Decoded fields** tab: value, units, type, enum meaning and the
  description from the XML.
- **Packet / raw bytes** tab: byte-by-byte header breakdown, the payload wire
  layout (showing which fields were truncated), signature details and a hex dump.
- Export the filtered messages to CSV.

## Running from source (Python 3.8+)

```bash
python3 tlog_viewer.py                      # GUI
python3 tlog_viewer.py flight.tlog          # GUI, open a file
python3 tlog_viewer.py --stats flight.tlog  # message counts
python3 tlog_viewer.py --cli flight.tlog    # print every message
python3 tlog_viewer.py --cli --full --type HEARTBEAT,STATUSTEXT flight.tlog
python3 tlog_viewer.py --csv out.csv flight.tlog
```

On Linux the GUI needs Tk (`sudo apt install python3-tk` on Debian or Ubuntu).
The Windows python.org installer includes it.

## Building stand-alone executables

PyInstaller can't cross-compile, so build each one on its own OS:

| OS      | Command               | Output                  |
|---------|-----------------------|-------------------------|
| Linux   | `./build_linux.sh`    | `dist/tlog_viewer`      |
| Windows | `build_windows.bat`   | `dist\tlog_viewer.exe`  |

The GitHub Actions workflow (`.github/workflows/build.yml`) builds both on
every push. When you push a `v*` tag, it also attaches both builds to a GitHub Release:

```bash
git tag v1.0.0 && git push origin v1.0.0
```

## Tests

```bash
python3 tests/test_decoder.py
```

The test checks CRC_EXTRA against the published values and decodes v1 and v2
(truncated) frames. It also checks that the reader recovers from junk bytes
between records. The decoder was also checked field by field against pymavlink
on a real 3,293-message ArduCopter log, with zero differences.

## File layout

| File | Purpose |
|------|---------|
| `tlog_viewer.py` | GUI (tkinter) and command-line front end |
| `tlog_parser.py` | .tlog record reader, MAVLink v1/v2 frame parser |
| `mavlink_defs.py` | XML loader, wire ordering, CRC_EXTRA, payload unpacking, enums |
| `mavlink_crc.py` | CRC-16/MCRF4XX |
| `definitions/` | MAVLink XML dialects |

## License

MIT. The MAVLink XML definitions in `definitions/` come from the
[MAVLink project](https://github.com/mavlink/mavlink) and are under its MIT license.
