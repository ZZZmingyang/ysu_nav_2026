"""Exercise actual PCD I/O, geometry, and transactional CLI behavior."""
import hashlib
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest


EXECUTABLE = str(Path(sys.argv.pop(1)).resolve())


def write_pcd(path, points, viewpoint="0 0 0 1 0 0 0", intensity=True):
    fields = "x y z intensity" if intensity else "x y z"
    count = 4 if intensity else 3
    pose = f"VIEWPOINT {viewpoint}\n" if viewpoint is not None else ""
    header = (f"VERSION .7\nFIELDS {fields}\nSIZE {' '.join(['4'] * count)}\n"
              f"TYPE {' '.join(['F'] * count)}\nCOUNT {' '.join(['1'] * count)}\n"
              f"WIDTH {len(points)}\nHEIGHT 1\n{pose}POINTS {len(points)}\nDATA binary\n")
    with path.open("wb") as stream:
        stream.write(header.encode())
        for point in points:
            stream.write(struct.pack("<" + "f" * count, *point[:count]))


def read_pcd(path):
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise AssertionError("missing PCD data")
            if line.startswith(b"DATA "):
                assert line.strip() == b"DATA binary"
                return list(struct.iter_unpack("<ffff", stream.read()))


def corridor(index):
    if index == 0:
        return [(2.05, .05, .05, 7)]
    return [(6.05, .05 + .2 * y, .05 + .2 * z, index * 1000 + (y + 15) * 31 + z + 15)
            for y in range(-15, 16) for z in range(-15, 16)]


class CleanupCLI(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="cleanup-test-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.raw = self.root / "raw"
        (self.raw / "clouds").mkdir(parents=True)
        rows = ["# backend_map 1", "# index timestamp tx ty tz qx qy qz qw"]
        for index in range(6):
            rows.append(f"{index} {10 + index} 0 0 0 0 0 0 1")
            write_pcd(self.raw / "clouds" / f"{index:06d}.pcd", corridor(index))
        (self.raw / "keyframes.txt").write_text("\n".join(rows) + "\n")

    def run_tool(self, *args, success=True):
        result = subprocess.run([EXECUTABLE, *map(str, args)], text=True, capture_output=True,
                                timeout=60)
        if success:
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        return result

    def clean(self, output="clean", *args, success=True, source=None):
        destination = self.root / output
        self.run_tool("--in", source or self.raw, "--out", destination, "--map-voxel", "0",
                      *args, success=success)
        return destination

    def assert_no_staging(self):
        self.assertFalse(list(self.root.glob("*.staging.*")))

    def test_bundle_removes_earlier_dynamic_point_and_preserves_input(self):
        def hashes():
            return {p.relative_to(self.raw): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in self.raw.rglob("*") if p.is_file()}
        before = hashes()
        (self.raw / "sc_descriptors.bin").write_bytes(b"stale descriptor must not be copied")
        output = self.clean()
        self.assertEqual(before, {key: value for key, value in hashes().items()
                                  if str(key) != "sc_descriptors.bin"})
        self.assertEqual(len(list((output / "clouds").glob("*.pcd"))), 5)
        self.assertEqual(len(read_pcd(output / "map.pcd")), 5 * 31 * 31)
        self.assertEqual(read_pcd(output / "clouds" / "000000.pcd"),
                         read_pcd(self.raw / "clouds" / "000001.pcd"))
        report = (output / "cleanup.txt").read_text()
        self.assertIn("removed_points 1\n", report)
        self.assertIn("# output_index source_index\n0 1\n1 2\n2 3\n3 4\n4 5\n", report)
        self.assertFalse((output / "sc_descriptors.bin").exists())
        self.assertIn("0 11 ", (output / "keyframes.txt").read_text())
        # 生成的几何包可再次读取，不依赖 z-localization。
        rerun = self.clean("rerun", source=output)
        self.assertIn("removed_points 0\n", (rerun / "cleanup.txt").read_text())
        self.assert_no_staging()

    def test_world_and_sensor_pcd_use_viewpoint_without_double_transform(self):
        sensor = self.root / "sensor"
        world = self.root / "world"
        (sensor / "pcd").mkdir(parents=True)
        (world / "pcd").mkdir(parents=True)
        half = math.sqrt(.5)
        pose = f"10 -4 2 {half} 0 0 {half}"
        for index in range(6):
            local = corridor(index)
            registered = [(10 - y, -4 + x, 2 + z, intensity) for x, y, z, intensity in local]
            write_pcd(sensor / "pcd" / f"{index:06d}.pcd", local, pose, intensity=False)
            write_pcd(world / "pcd" / f"{index:06d}.pcd", registered, pose, intensity=False)
        a = self.clean("a", "--pcd-frame", "sensor", source=sensor)
        b = self.clean("b", "--pcd-frame", "world", source=world / "pcd")
        for output in (a, b):
            self.assertIn("removed_points 1\n", (output / "cleanup.txt").read_text())
            points = read_pcd(output / "map.pcd")
            self.assertEqual(len(points), 5 * 31 * 31)
            for x, y, z, intensity in points:
                self.assertAlmostEqual(y, 2.05, places=4)
                self.assertEqual(intensity, 0)
        for left, right in zip(read_pcd(a / "map.pcd"), read_pcd(b / "map.pcd")):
            for x, y in zip(left, right):
                self.assertAlmostEqual(x, y, places=4)

    def test_nonempty_output_is_preserved(self):
        output = self.root / "occupied"
        output.mkdir()
        sentinel = output / "keep.txt"
        sentinel.write_text("keep")
        self.clean("occupied", success=False)
        self.assertEqual(sentinel.read_text(), "keep")
        self.assert_no_staging()

    def test_empty_output_is_accepted(self):
        (self.root / "empty").mkdir()
        self.assertTrue((self.clean("empty") / "map.pcd").exists())
        self.assert_no_staging()

    def test_default_voxel_reduces_global_map_only(self):
        output = self.root / "downsampled"
        self.run_tool("--in", self.raw, "--out", output)
        self.assertLess(len(read_pcd(output / "map.pcd")), 5 * 31 * 31)
        self.assertEqual(len(read_pcd(output / "clouds" / "000000.pcd")), 31 * 31)
        self.assertIn("removed_points 1\n", (output / "cleanup.txt").read_text())

    def test_input_alias_and_child_outputs_are_rejected(self):
        alias = self.root / "alias"
        alias.symlink_to(self.raw, target_is_directory=True)
        for output in (self.raw, self.raw / "nested", alias / "nested"):
            self.run_tool("--in", self.raw, "--out", output, success=False)
        self.assertFalse((self.raw / "nested").exists())

    def test_corrupt_input_rolls_back_output(self):
        (self.raw / "clouds" / "000005.pcd").unlink()
        self.clean(success=False)
        self.assertFalse((self.root / "clean").exists())
        self.assert_no_staging()

    def test_invalid_arguments_and_poses_fail(self):
        for options in (("--threads", "0"), ("--voxel-resolution", "nan"),
                        ("--free-observations", "2x"), ("--map-voxel", "-1"),
                        ("--pcd-frame", "invalid"), ("--unknown", "1")):
            self.clean("invalid", *options, success=False)
        (self.raw / "keyframes.txt").write_text("0 10 0 0 0 0 0 0 0\n")
        self.clean("invalid", success=False)
        self.assertFalse((self.root / "invalid").exists())
        self.assert_no_staging()

    def test_sequence_requires_viewpoint(self):
        sequence = self.root / "pcd"
        sequence.mkdir()
        write_pcd(sequence / "000000.pcd", corridor(0), viewpoint=None)
        result = self.run_tool("--in", sequence, "--out", self.root / "missing",
                               "--pcd-frame", "world", success=False)
        self.assertIn("VIEWPOINT", result.stderr)
        self.assertFalse((self.root / "missing").exists())
        self.assert_no_staging()

    def test_help(self):
        self.assertIn("--pcd-frame", self.run_tool("--help").stdout)


if __name__ == "__main__":
    unittest.main()
