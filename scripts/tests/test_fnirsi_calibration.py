import sys
import tempfile
import unittest
from pathlib import Path
from zlib import crc32

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from backup_fnirsi_calibration import CHUNK_BYTES, PAGE_BYTES, save_page, verify_page

PAGE = bytes(range(256)) * (PAGE_BYTES // 256)


class MockPort:
    def __init__(self):
        self.first = self.second = PAGE
        self.checksum = crc32(PAGE)
        self.identity = b"OpenOSC,FNIRSI 2C53T,0,DEV"
        self.command = b""
        self.chunks = 0

    def write(self, request):
        self.command = request.rstrip(b"\n")
        return len(request)

    def read_until(self, delimiter, size):
        if self.command == b"*IDN?":
            reply = self.identity
        elif self.command == b"CAL:FACT:CRC?":
            reply = f"{self.checksum:08X}".encode("ascii")
        else:
            offset = int(self.command.removeprefix(b"CAL:FACT:DATA? "))
            page = self.first if self.chunks < PAGE_BYTES // CHUNK_BYTES else self.second
            reply = page[offset:offset + CHUNK_BYTES].hex().encode("ascii")
            self.chunks += 1
        return (reply + delimiter)[:size]


class CalibrationBackupTest(unittest.TestCase):
    def test_verifies_both_reads(self):
        port = MockPort()
        self.assertEqual(verify_page(port), (PAGE, crc32(PAGE)))
        self.assertEqual(port.chunks, 2 * PAGE_BYTES // CHUNK_BYTES)

    def test_rejects_wrong_device(self):
        port = MockPort()
        port.identity = b"OpenOSC,ZT703S,0,DEV"
        with self.assertRaisesRegex(ValueError, "does not identify"):
            verify_page(port)
        self.assertEqual(port.chunks, 0)

    def test_rejects_changed_pages(self):
        port = MockPort()
        port.second = b"\x01" + port.first[1:]
        with self.assertRaisesRegex(ValueError, "disagree"):
            verify_page(port)

    def test_rejects_bad_crc(self):
        port = MockPort()
        port.checksum ^= 1
        with self.assertRaisesRegex(ValueError, "disagree"):
            verify_page(port)

    def test_saves_only_a_matching_page_to_a_new_path(self):
        with tempfile.TemporaryDirectory() as directory:
            before = Path(directory) / "before.bin"
            output = Path(directory) / "after.bin"
            before.write_bytes(PAGE)
            with self.assertRaisesRegex(ValueError, "differs"):
                save_page(output, PAGE[::-1], before)
            self.assertFalse(output.exists())
            save_page(output, PAGE, before=before)
            with self.assertRaises(FileExistsError):
                save_page(output, PAGE[::-1])
            self.assertEqual(output.read_bytes(), PAGE)


if __name__ == "__main__":
    unittest.main()
