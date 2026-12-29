"""Parity and archive checks for the optional one-worker comparison."""
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


class ComparisonTests(unittest.TestCase):
    def test_changed_archive(self):
        from scripts.nvs_compare import verify_digest
        with TemporaryDirectory() as d:
            path = Path(d) / "compiler.tar.gz"
            path.write_bytes(b"archive")
            digest = hashlib.sha256(b"archive").hexdigest()
            verify_digest(path, digest)
            path.write_bytes(b"changed")
            with self.assertRaises(ValueError):
                verify_digest(path, digest)

    def test_integration_signature(self):
        from scripts.nvs_compare import matching
        args = ["--e32"]
        good = "e32 layers=750 topo_paths=7574 geom_hash=0x8a9a66786ae30264"
        ref = matching(good, args, None)
        self.assertTrue(ref)
        self.assertEqual(matching(good + " comb_us=50", args, ref), ref)
        for out in ("", "e32 layers=750", good.replace("7574", "7573"), good.replace("ae3", "ae2")):
            with self.assertRaises(ValueError):
                matching(out, args, ref)

    def test_motion_artifacts(self):
        from scripts.nvs_compare import compare_outputs
        with TemporaryDirectory() as d:
            ref, other = (Path(d) / x for x in ("ref", "new"))
            for p in (ref, other):
                p.write_bytes(b"G1 X1.250\n")
                p.with_suffix(".plan").write_bytes(b"0123456789abcdef")
            compare_outputs(ref, other)
            other.write_bytes(b"G1 X1.251\n")
            with self.assertRaises(ValueError):
                compare_outputs(ref, other)
            other.write_bytes(ref.read_bytes())
            other.with_suffix(".plan").write_bytes(b"0123456789abcdeg")
            with self.assertRaises(ValueError):
                compare_outputs(ref, other)
            for p in (ref, other):
                p.with_suffix(".plan").write_bytes(b"")
            with self.assertRaises(ValueError):
                compare_outputs(ref, other)
