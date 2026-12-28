# OSM importer regression tests

Install the importer dependencies (`pyproj`, `shapely`, `lxml`, and `webcolors`) and run from the repository root:

```sh
python -m unittest discover -s resources/osm_importer/tests -v
```

`test_tag_values.py` runs the importer on small maps with tag values which are not plain numbers or CSS color names.

`test_elevation.py` uses the real projection, importer, and world exporters with a synthetic OSM file.
Only the remote elevation service is replaced with a deterministic slope. No service credentials
or simulator installation are required; the tests check generated world data, not rendered output.
