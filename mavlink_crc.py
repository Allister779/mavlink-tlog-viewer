"""CRC-16/MCRF4XX (the "X.25" checksum used by MAVLink)."""


class x25crc:
    __slots__ = ("crc",)

    def __init__(self, data=b""):
        self.crc = 0xFFFF
        if data:
            self.accumulate(data)

    def accumulate(self, data):
        crc = self.crc
        for b in data:
            tmp = b ^ (crc & 0xFF)
            tmp = (tmp ^ (tmp << 4)) & 0xFF
            crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
        self.crc = crc

    def accumulate_str(self, s):
        self.accumulate(s.encode("ascii"))
