"""
Load MAVLink message definitions straight from the XML dialect files and
derive everything needed for decoding, following
https://mavlink.io/en/guide/serialization.html :

  * field reordering on the wire (base fields sorted by type size, largest
    first, stable; extension fields appended in XML order, never reordered)
  * CRC_EXTRA seed for each message
  * struct format strings for unpacking payloads (little-endian)
"""

import os
import struct
import xml.etree.ElementTree as ET

from mavlink_crc import x25crc

# type name -> (struct code, size in bytes)
TYPE_INFO = {
    "char": ("c", 1),
    "int8_t": ("b", 1),
    "uint8_t": ("B", 1),
    "int16_t": ("h", 2),
    "uint16_t": ("H", 2),
    "int32_t": ("i", 4),
    "uint32_t": ("I", 4),
    "float": ("f", 4),
    "int64_t": ("q", 8),
    "uint64_t": ("Q", 8),
    "double": ("d", 8),
}


class FieldDef:
    __slots__ = ("name", "type", "base_type", "array_len", "units", "enum",
                 "display", "description", "is_extension", "size", "offset",
                 "struct_code")

    def __init__(self, elem, is_extension):
        self.name = elem.get("name")
        self.type = elem.get("type")
        t = self.type
        self.array_len = 0
        if "[" in t:
            t, n = t.split("[", 1)
            self.array_len = int(n.rstrip("]"))
        if t == "uint8_t_mavlink_version":
            t = "uint8_t"
        self.base_type = t
        self.units = elem.get("units", "")
        self.enum = elem.get("enum", "")
        self.display = elem.get("display", "")
        self.description = " ".join((elem.text or "").split())
        self.is_extension = is_extension
        code, sz = TYPE_INFO[t]
        self.struct_code = code
        self.size = sz * max(1, self.array_len)
        self.offset = 0

    @property
    def elem_size(self):
        return TYPE_INFO[self.base_type][1]


class MessageDef:
    def __init__(self, elem, source):
        self.id = int(elem.get("id"))
        self.name = elem.get("name")
        self.source = source
        d = elem.find("description")
        self.description = " ".join((d.text or "").split()) if d is not None else ""
        self.fields = []  # XML (definition) order
        ext = False
        for child in elem:
            if child.tag == "extensions":
                ext = True
            elif child.tag == "field":
                self.fields.append(FieldDef(child, ext))

        base = [f for f in self.fields if not f.is_extension]
        exts = [f for f in self.fields if f.is_extension]
        # Python's sort is stable, as required by the spec.
        base_sorted = sorted(base, key=lambda f: f.elem_size, reverse=True)
        self.wire_fields = base_sorted + exts

        off = 0
        fmt = "<"
        for f in self.wire_fields:
            f.offset = off
            off += f.size
            fmt += (str(f.array_len) if f.array_len else "") + f.struct_code
        self.wire_length = off
        self.base_length = sum(f.size for f in base)
        self.struct = struct.Struct(fmt)
        self.crc_extra = self._compute_crc_extra(base_sorted)

    def _compute_crc_extra(self, base_sorted):
        crc = x25crc()
        crc.accumulate_str(self.name + " ")
        for f in base_sorted:
            crc.accumulate_str(f.base_type + " ")
            crc.accumulate_str(f.name + " ")
            if f.array_len:
                crc.accumulate(bytes([f.array_len]))
        return (crc.crc & 0xFF) ^ (crc.crc >> 8)

    def decode(self, payload, v1=False):
        """Decode a payload into an ordered list of (FieldDef, value).

        MAVLink 2 strips trailing zero bytes from the payload, so it is
        zero-padded back to full length before unpacking. For MAVLink 1
        frames extension fields are not transmitted and are left out."""
        if len(payload) < self.wire_length:
            payload = bytes(payload) + bytes(self.wire_length - len(payload))
        elif len(payload) > self.wire_length:
            payload = bytes(payload[:self.wire_length])
        raw = self.struct.unpack(payload)
        values = {}
        i = 0
        for f in self.wire_fields:
            if f.array_len:
                v = raw[i:i + f.array_len]
                i += f.array_len
                if f.base_type == "char":
                    v = b"".join(v).split(b"\0", 1)[0].decode("latin-1")
                else:
                    v = list(v)
            else:
                v = raw[i]
                i += 1
                if f.base_type == "char":
                    v = v.split(b"\0", 1)[0].decode("latin-1")
            values[f.name] = v
        out = []
        for f in self.fields:  # present in XML order (like the docs)
            if v1 and f.is_extension:
                continue
            out.append((f, values[f.name]))
        return out


class EnumDef:
    def __init__(self, elem):
        self.name = elem.get("name")
        self.bitmask = elem.get("bitmask", "").lower() == "true"
        self.entries = {}
        for e in elem.findall("entry"):
            v = e.get("value")
            if v is None:
                continue
            try:
                self.entries[int(v, 0)] = e.get("name")
            except ValueError:
                pass

    def merge(self, other):
        self.entries.update(other.entries)
        self.bitmask = self.bitmask or other.bitmask

    def describe(self, value):
        if not isinstance(value, int):
            return ""
        if self.bitmask or (value not in self.entries and value > 0
                            and all(k & (k - 1) == 0 for k in self.entries if k)):
            if value == 0:
                return self.entries.get(0, "")
            names, rest = [], value
            for k in sorted(self.entries):
                if k and value & k == k:
                    names.append(self.entries[k])
                    rest &= ~k
            if rest:
                names.append("0x%X" % rest)
            return " | ".join(names)
        return self.entries.get(value, "")


class Dialect:
    def __init__(self, xml_path):
        self.messages = {}
        self.messages_by_name = {}
        self.enums = {}
        self.files = []
        self.missing_includes = []
        self._load(os.path.abspath(xml_path), set())

    def _load(self, path, seen):
        if path in seen:
            return
        seen.add(path)
        root = ET.parse(path).getroot()
        base_dir = os.path.dirname(path)
        for inc in root.findall("include"):
            inc_path = os.path.join(base_dir, inc.text.strip())
            if os.path.isfile(inc_path):
                self._load(inc_path, seen)
            else:
                self.missing_includes.append(inc.text.strip())
        self.files.append(os.path.basename(path))
        for e in root.iter("enum"):
            ed = EnumDef(e)
            if ed.name in self.enums:
                self.enums[ed.name].merge(ed)
            else:
                self.enums[ed.name] = ed
        msgs = root.find("messages")
        if msgs is not None:
            for m in msgs.findall("message"):
                md = MessageDef(m, os.path.basename(path))
                self.messages[md.id] = md
                self.messages_by_name[md.name] = md

    # ArduPilot HEARTBEAT.custom_mode -> flight-mode enum, keyed by MAV_TYPE
    _AP_MODE_ENUMS = (
        ({2, 3, 4, 13, 14, 15, 29, 35}, "COPTER_MODE"),  # multirotors / heli
        ({1, 16, 19, 20, 21, 22, 23, 24, 25}, "PLANE_MODE"),
        ({10, 11}, "ROVER_MODE"),
        ({12}, "SUB_MODE"),
        ({7}, "TRACKER_MODE"),
    )

    def describe_value(self, field, value, message=None):
        """Human readable meaning of an enum / bitmask value ("" if none).

        `message` is the dict of all decoded fields, used for context
        dependent values such as HEARTBEAT.custom_mode."""
        if message is not None and field.name == "custom_mode" \
                and message.get("autopilot") == 3:  # MAV_AUTOPILOT_ARDUPILOTMEGA
            t = message.get("type")
            for types, en in self._AP_MODE_ENUMS:
                if t in types and en in self.enums:
                    return self.enums[en].entries.get(value, "")
        if not field.enum or field.enum not in self.enums:
            return ""
        en = self.enums[field.enum]
        if isinstance(value, list):
            return ", ".join(en.describe(v) or str(v) for v in value)
        return en.describe(value)


def definitions_dir():
    """Folder containing the XML files (works when frozen by PyInstaller)."""
    import sys
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, "definitions")


def available_dialects():
    d = definitions_dir()
    return sorted(f[:-4] for f in os.listdir(d) if f.endswith(".xml"))


def load_dialect(name_or_path="ardupilotmega"):
    if os.path.isfile(name_or_path):
        return Dialect(name_or_path)
    return Dialect(os.path.join(definitions_dir(), name_or_path + ".xml"))
