#!/usr/bin/env python3
import hashlib
from pathlib import Path
import struct
import tempfile
import unittest
from build_factory_image import assemble
from h743_boot_cli import BootError, crc32c


class FactoryImageTest(unittest.TestCase):
    def inputs(self, root):
        boot, app = root / 'boot.bin', root / 'app.bin'
        boot.write_bytes(struct.pack('<II', 0x24080000, 0x08000009) + b'B' * 56)
        app.write_bytes(struct.pack('<II', 0x24080000, 0x08020009) + b'A' * 89)
        return boot, app

    def test_layout_commit_and_sparse_hex(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            boot, app = self.inputs(root)
            out = root / 'factory.bin'
            result = assemble(boot, app, out)
            blob = out.read_bytes()
            self.assertEqual(len(blob), 0x200000)
            self.assertEqual(blob[:64], boot.read_bytes())
            self.assertEqual(blob[0x20000:0x20000 + 97], app.read_bytes())
            self.assertEqual(blob[0x1C0000:], b'\xff' * 0x40000)
            meta = blob[0x1C0000 - 32:0x1C0000]
            fields = struct.unpack('<8I', meta)
            self.assertEqual(fields[:5], (0x314D3748, 1, 1, 0x08020000, 97))
            self.assertEqual(fields[5], crc32c(app.read_bytes()))
            self.assertEqual(fields[6], 0xFFFFFFFF ^ 97)
            self.assertEqual(fields[7], crc32c(meta[:28]))
            self.assertEqual(result['sha256'], hashlib.sha256(blob).hexdigest())
            upper = 0
            for line in out.with_suffix('.hex').read_text().splitlines():
                raw = bytes.fromhex(line[1:])
                self.assertEqual(sum(raw) & 255, 0)
                count, hi, lo, kind = raw[:4]
                if kind == 4:
                    upper = int.from_bytes(raw[4:6], 'big') << 16
                elif kind == 0:
                    offset = upper + (hi << 8 | lo) - 0x08000000
                    self.assertEqual(blob[offset:offset + count], raw[4:-1])

    def test_reject_wrong_origin_and_output_alias(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            boot, app = self.inputs(root)
            with self.assertRaises(BootError):
                assemble(boot, app, app)
            original = boot.read_bytes()
            app.write_bytes(struct.pack('<II', 0x24080000, 0x081C0009) + b'A' * 56)
            with self.assertRaises(BootError):
                assemble(boot, app, root / 'bad.bin')
            self.assertEqual(boot.read_bytes(), original)
            self.assertFalse((root / 'bad.bin').exists())


if __name__ == '__main__':
    unittest.main()
