"""Export the offline fixture and check the pack against its manifest."""
import hashlib
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest

EXPORT, FIXTURES = sys.argv[1], Path(sys.argv[2]).resolve()
ORIGIN = '32.3645,-90.8431'


def export(output, *options, origin=ORIGIN):
    return subprocess.run([EXPORT, '--origin', origin, '--url', f'file://{FIXTURES}/tileset.json', '--output', str(output),
                           '--timeout', '30', *options], capture_output=True, text=True, timeout=60)


class Provider(SimpleHTTPRequestHandler):
    """Serve the fixture, except for one missing file and one stalled file."""
    missing = stalled = None
    release = threading.Event()

    def do_GET(self):
        if self.path == f'/{self.missing}':
            self.send_error(404)
        elif self.path == f'/{self.stalled}':
            self.send_response(200)
            self.send_header('Content-Length', '1000')
            self.end_headers()
            self.wfile.flush()
            self.release.wait(30)
        else:
            super().do_GET()

    def log_message(self, *_):
        pass


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.output = Path(self.temporary.name)/'worlds'/'fixture'

    def assertFails(self, result, message):
        self.assertEqual(result.returncode, 1, result.stdout)
        self.assertIn(message, result.stderr)
        self.assertEqual([p for p in Path(self.temporary.name).rglob('*') if p.name != 'worlds'], [])

    def test_fixture(self):
        result = export(self.output, '--radius', '40')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([p.name for p in self.output.parent.iterdir()], ['fixture'])
        manifest = json.loads((self.output/'manifest.json').read_text())
        self.assertEqual((manifest['name'], manifest['schema'], manifest['mode']), ('fixture', 1, 'cesium_static'))
        self.assertAlmostEqual(manifest['origin']['ellipsoid_height'], 100, delta=.01)
        # Four detailed tiles replace the coarse one.
        self.assertEqual(len(manifest['visuals']), 4)
        self.assertGreater(manifest['maximum'][2], 4)
        listed = set(manifest['files_sha256'])
        present = {str(p.relative_to(self.output)) for p in self.output.rglob('*') if p.is_file()}
        self.assertEqual(listed | {'manifest.json'}, present)
        for name, digest in manifest['files_sha256'].items():
            self.assertEqual(hashlib.sha256((self.output/name).read_bytes()).hexdigest(), digest)

    def test_detail_selects_the_coarse_tile(self):
        result = export(self.output, '--radius', '40', '--detail', '50')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads((self.output/'manifest.json').read_text())['triangles'], 2)

    def test_failures_leave_nothing_behind(self):
        self.assertFails(export(self.output, '--radius', '100'), 'no surface near')
        self.assertFails(export(self.output, '--radius', '45', '--spawn', '27,28'), 'nearest clear spot')
        self.assertFails(export(self.output, '--radius', '40', '--spawn', 'x,0'), 'needs a number')
        self.assertFails(export(self.output, '--radius', '40', '--url', f'file://{FIXTURES}/missing.json', '--timeout', '1'), 'Export failed')

    def test_provider_failures_leave_no_partial_pack(self):
        cases = [(dict(missing='tileset.json'), '30', 'HTTP 404'), (dict(missing='tile_3.glb'), '30', 'HTTP 404'),
                 (dict(stalled='tile_3.glb'), '2', 'stalled')]
        for behavior, timeout, message in cases:
            with self.subTest(**behavior):
                handler = type('Handler', (Provider,), dict(behavior, release=threading.Event()))
                server = ThreadingHTTPServer(('127.0.0.1', 0), lambda *a: handler(*a, directory=str(FIXTURES)))
                threading.Thread(target=server.serve_forever, daemon=True).start()
                try:
                    url = f'http://127.0.0.1:{server.server_port}/tileset.json'
                    self.assertFails(export(self.output, '--radius', '40', '--url', url, '--timeout', timeout), message)
                finally:
                    handler.release.set()
                    server.shutdown()
                    server.server_close()

    def test_existing_output_is_kept(self):
        self.output.mkdir(parents=True)
        (self.output/'notes').write_text('keep')
        self.assertIn('already exists', export(self.output, '--radius', '40').stderr)
        self.assertEqual((self.output/'notes').read_text(), 'keep')


if __name__ == '__main__':
    unittest.main(argv=sys.argv[:1])
