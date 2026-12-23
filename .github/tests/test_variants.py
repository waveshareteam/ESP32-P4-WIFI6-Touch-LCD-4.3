"""Verify the product profiles against the actual example and overlay files."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class ProfileTests(unittest.TestCase):
    def test_diagnostic_profiles_are_bound_to_the_product(self):
        product = json.loads((ROOT / ".github/product.json").read_text())
        for profile, count in (("variants", 8), ("all", 20), ("ai", 1)):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as temp:
                output = Path(temp) / "output"
                subprocess.run([sys.executable, ".github/scripts/variants.py"], check=True, cwd=ROOT,
                               env=dict(os.environ, GITHUB_OUTPUT=str(output), PROFILE=profile))
                values = dict(line.split("=", 1) for line in output.read_text().splitlines())
                self.assertEqual(values["board"], product["board_manager"]["board"])
                self.assertEqual(values["target"], product["target"])
                rows = json.loads(values["matrix"])["include"]
                self.assertEqual(len(rows), count)
                for row in rows:
                    self.assertEqual([row["idf_version"]], product["esp_idf"]["versions"])
                    for overlay in row["sdkconfig_defaults"].split(";"):
                        self.assertTrue((ROOT / row["example"] / overlay).is_file())
