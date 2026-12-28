# Copyright 1996-2026 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Regression tests for OSM tag values which are valid but are not plain numbers or CSS color names."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from xml.sax.saxutils import quoteattr

IMPORTER = Path(__file__).resolve().parents[1] / 'importer.py'


class TestTagValues(unittest.TestCase):
    """Compare the worlds exported by the importer command from maps which differ by one tag only."""

    def import_map(self, node=None, way=None):
        """Import a map made of one tagged node and one tagged closed way and return the exported world."""
        def tags(values):
            return ''.join(f'  <tag k={quoteattr(k)} v={quoteattr(v)}/>\n' for k, v in (values or {}).items())

        xml = '<osm version="0.6">\n <bounds minlat="46.51" minlon="6.55" maxlat="46.512" maxlon="6.551"/>\n'
        for i, (lon, lat) in enumerate(((6.5502, 46.5104), (6.5508, 46.5104), (6.5508, 46.5116), (6.5502, 46.5116))):
            xml += f' <node id="{i}" lon="{lon}" lat="{lat}"/>\n'
        xml += f' <node id="4" lon="6.5505" lat="46.511">\n{tags(node)} </node>\n'
        xml += ' <way id="10">\n' + ''.join(f'  <nd ref="{i}"/>\n' for i in (0, 1, 2, 3, 0)) + tags(way) + ' </way>\n</osm>\n'
        with tempfile.TemporaryDirectory() as directory:
            input_path = Path(directory) / 'map.osm'
            output_path = Path(directory) / 'map.wbt'
            input_path.write_text(xml)
            result = subprocess.run([sys.executable, str(IMPORTER), f'--input={input_path}', f'--output={output_path}'],
                                    capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return output_path.read_text()

    def test_maxspeed_without_number(self):
        """The default speed limit of the road is used if "maxspeed" gives no speed."""
        expected = self.import_map(way={'highway': 'motorway'})
        self.assertIn('speedLimit %f\n' % (130 / 3.6), expected)
        for value in ('none', 'signals', 'variable', 'DE:motorway'):
            with self.subTest(maxspeed=value):
                self.assertEqual(self.import_map(way={'highway': 'motorway', 'maxspeed': value}), expected)

    def test_maxspeed_walk(self):
        """The walking speed is the one of the German living streets."""
        self.assertIn('speedLimit %f\n' % (7 / 3.6), self.import_map(way={'highway': 'service', 'maxspeed': 'walk'}))

    def test_tree_size(self):
        """The height and the crown diameter of a tree may contain a unit, they are ignored without any number."""
        for value in ('12', '12 m'):
            with self.subTest(height=value):
                self.assertIn('  height 12.000\n  radius 6.000\n', self.import_map(node={'natural': 'tree', 'height': value}))
            with self.subTest(diameter_crown=value):
                self.assertIn('  radius 6.000\n', self.import_map(node={'natural': 'tree', 'diameter_crown': value}))
        expected = self.import_map(node={'natural': 'tree'})
        for key in ('height', 'diameter_crown'):
            with self.subTest(key=key):
                self.assertEqual(self.import_map(node={'natural': 'tree', key: 'unknown'}), expected)

    def test_bounds_in_tag(self):
        """Only the "bounds" element defines the bounds of the map."""
        self.assertEqual(self.import_map(way={'golf': 'out_of_bounds'}), self.import_map())

    def test_layer(self):
        """The first layer is used if there are several ones, and the ground layer if there is no number."""
        for key in ('highway', 'building'):
            for value, layer in (('0;1', '0'), ('1;2', '1'), ('ground', '0')):
                with self.subTest(key=key, layer=value):
                    self.assertEqual(self.import_map(way={key: 'residential', 'layer': value}),
                                     self.import_map(way={key: 'residential', 'layer': layer}))

    def test_invalid_lanes(self):
        """The default number of lanes of the road is used if "lanes" is not a positive integer."""
        expected = self.import_map(way={'highway': 'primary'})
        self.assertIn('numberOfLanes 2\n  numberOfForwardLanes 1\n', expected)
        for value in ('1.5', '2;3', '0'):
            with self.subTest(lanes=value):
                self.assertEqual(self.import_map(way={'highway': 'primary', 'lanes': value}), expected)

    def test_unknown_color(self):
        """A color which cannot be converted is ignored."""
        expected = self.import_map(way={'building': 'house'})
        for key in ('building:colour', 'roof:colour'):
            for value in ('cream', '#beige'):
                with self.subTest(key=key, color=value):
                    self.assertEqual(self.import_map(way={'building': 'house', key: value}), expected)


if __name__ == '__main__':
    unittest.main()
