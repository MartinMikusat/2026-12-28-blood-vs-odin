"""Regression cases for incomplete results and tied rankings."""
import unittest
from showdown import signature, winners


class ComparisonTests(unittest.TestCase):
    def test_fused_signature(self):
        line = "fused layers=1 topo_hash=0xaa max_err_bits=0x01 snap_hash=0xbb"
        baseline = signature(line, ["--fused"])
        self.assertTrue(baseline)
        self.assertEqual(baseline, signature(line + " topo_us=42", ["--fused"]))
        self.assertNotEqual(baseline, signature(line.replace("0xbb", "0xcc"), ["--fused"]))
        self.assertFalse(signature(line.split(" snap_hash")[0], ["--fused"]))

    def test_invalid_result(self):
        self.assertFalse(signature("m3_real mismatches=1 bool_hash=0xaa vatti_hash=0xbb", ["--m3-real"]))
        self.assertFalse(signature("e32 layers=1", ["--e32"]))

    def test_tied_builds(self):
        rows = [("mode", "LLVM-safe", 190), ("mode", "LLVM-nb-lto", 190)]
        self.assertEqual(winners(rows, 2), "LLVM")
        self.assertEqual(winners(rows + [("mode", "ASG-safe", 190)], 2), "tie")


if __name__ == "__main__":
    unittest.main()
