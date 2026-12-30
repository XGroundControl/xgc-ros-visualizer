"""Exercise the existing builder's SDK selection without compiling dependencies."""
import json
import os
import re
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


class PublishedSdkConsumption(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.bin = self.root / 'bin'
        self.bin.mkdir()
        # Capture the real Docker payload; execute only its dependency selection
        # with fake apt. No containers, network, compiler or Cargo is started.
        docker = self.bin / 'docker'
        docker.write_text('''#!/usr/bin/env python3
import json, os, pathlib, subprocess, sys
body = sys.stdin.read()
log = pathlib.Path(os.environ['SDK_TEST_LOG'])
with log.open('a') as out:
    out.write(json.dumps({'args':sys.argv[1:], 'body':body})+'\\n')
env = dict(os.environ)
for index, arg in enumerate(sys.argv):
    if arg == '-e' and '=' in sys.argv[index+1]:
        key, value = sys.argv[index+1].split('=', 1)
        env[key] = value
start = body.find('if [[ "$XGC2_EXTERNAL_ZENOHC" != 1 ]]; then')
if start >= 0:
    selection = body[start:body.index('chown ', start)]
    selection = selection.replace('/source/.xgc2/scripts/sdk-version.sh',os.environ['SDK_TEST_SELECTOR'])
    result = subprocess.run(['bash','-ec',selection], env=env)
    if result.returncode: sys.exit(result.returncode)
    start = body.index('if [[ "$XGC2_EXTERNAL_ZENOHC" == 1 ]]; then')
    end = body.index('ros_prefix_path=', start)
    selection = body[start:end]+'printf "%s" "$sdk_prefix"'
    result = subprocess.run(['bash','-ec',selection],env=env,capture_output=True)
    pathlib.Path(os.environ['SDK_TEST_PREFIX']).write_bytes(result.stdout)
    sys.exit(result.returncode)
''')
        docker.chmod(0o755)
        apt = self.bin / 'apt-get'
        apt.write_text('#!/bin/bash\nprintf "%s\\n" "$*" >> "$SDK_TEST_APT"\nexit "${SDK_TEST_APT_EXIT:-0}"\n')
        apt.chmod(0o755)
        self.env = dict(os.environ, PATH=str(self.bin)+os.pathsep+os.environ['PATH'],
                        SDK_TEST_LOG=str(self.root/'docker.jsonl'),
                        SDK_TEST_APT=str(self.root/'apt.txt'), SDK_TEST_PREFIX=str(self.root/'prefix'))
        self.env["SDK_TEST_SELECTOR"] = str(ROOT / ".xgc2/scripts/sdk-version.sh")
        cache = self.bin / "apt-cache"
        packages = {'xgc-zenoh', 'libxgc-xrpc-dev', 'xgc-protobuf-dev', 'xgc-vrpn-zenoh-dev'}
        selector = Path(self.env["SDK_TEST_SELECTOR"]).read_text()
        self.pins = {package: version for package, version in re.findall(
            r'^  ([a-z0-9-]+):focal\) target=([0-9A-Za-z.+~-]+) ', selector, re.M)
            if package in packages}
        self.assertEqual(set(self.pins), packages)
        cases = ''.join(f'{key}) version="{pin}";;\n' for key, pin in self.pins.items())
        cache.write_text('#!/bin/bash\ncase "${!#}" in\n' + cases +
                         '*) exit 2;;\nesac\n'
                         'if [[ "${!#}" == "${SDK_TEST_PACKAGE:-}" ]]; then version=0.0.0; fi\n'
                         'echo "Candidate: ${SDK_TEST_OVERRIDE:-$version}"\n')
        cache.chmod(0o755)
        self.env.pop('XGC2_ZENOHC_PREFIX', None)

    def build(self, *args):
        return subprocess.run(['bash', str(ROOT/'.xgc2/scripts/build_debs_in_docker.sh'),
                               '--work-dir', str(self.root/'work'), '--output-dir', str(self.root/'out'), *args],
                              env=self.env, capture_output=True, text=True)

    def calls(self):
        return [json.loads(line) for line in (self.root/'docker.jsonl').read_text().splitlines()]

    def test_default_installs_exact_production_sdk_without_source_build(self):
        result = self.build()
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.calls()
        self.assertEqual(len(calls), 2)
        self.assertIn('sdk-version.sh xgc-zenoh focal', calls[0]['body'])
        self.assertLess(calls[0]['body'].index("cmake --build /work/build -j1"),
                        calls[0]['body'].index("ros-noetic-xgc-fs150-description"))
        installed = (self.root / 'apt.txt').read_text().split()
        for package, version in self.pins.items():
            self.assertIn(f'{package}={version}', installed)
        self.assertEqual((self.root/'prefix').read_text(), '/opt/xgc/zenoh')
        for forbidden in ('cargo', 'rustup', 'build_zenoh_sdk', 'codeload.github.com'):
            self.assertNotIn(forbidden, calls[0]['body'])
        for call in calls:
            self.assertIn('XGC2_APT_SOURCE_URL', call['args'])
            self.assertNotIn('XGC2_APT_OVERLAY_URL', call['args'])
            self.assertIn('bash /source/.xgc2/scripts/product-apt.sh focal', call['body'])
            self.assertNotIn('trusted=yes', call['body'])

    def test_staging_input_is_refused_before_starting_a_container(self):
        self.env["XGC2_APT_OVERLAY_URL"] = "https://example.invalid/staging/demo"
        result = self.build()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("published package index", result.stderr)
        self.assertFalse((self.root / "docker.jsonl").exists())

    def test_each_selected_sdk_rejects_index_drift(self):
        for package in self.pins:
            with self.subTest(package=package):
                self.env["SDK_TEST_PACKAGE"] = package
                result = self.build()
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(f"Expected {package}=", result.stderr)

    def test_mismatched_sdk_fails_before_installation(self):
        self.env["SDK_TEST_OVERRIDE"] = "0.0.0-1~focal"
        result = self.build()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Expected xgc-zenoh=", result.stderr)
        self.assertFalse((self.root / "apt.txt").exists())

    def test_offline_prefix_is_read_only_and_does_not_install_another_sdk(self):
        sdk = self.root/'offline-sdk'
        (sdk/'include').mkdir(parents=True)
        (sdk/'lib').mkdir()
        (sdk/'include/zenoh.h').touch()
        (sdk/'lib/libzenohc.a').touch()
        result = self.build('--zenoh-prefix', str(sdk))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(str(sdk)+':/zenoh-sdk:ro', self.calls()[0]['args'])
        self.assertNotIn('xgc-zenoh', (self.root/'apt.txt').read_text())
        self.assertEqual((self.root/'prefix').read_text(), '/zenoh-sdk')

    def test_missing_published_dependency_fails_without_source_fallback(self):
        self.env['SDK_TEST_APT_EXIT'] = '42'
        result = self.build()
        self.assertEqual(result.returncode, 42, result.stderr)
        self.assertEqual(len(self.calls()), 1)
        self.assertFalse((self.root/'prefix').exists())

    def test_build_metadata_matches_static_dependency_consumption(self):
        package = ET.parse(ROOT/'package.xml').getroot()
        dependency = package.find("build_depend[.='xgc-zenoh']")
        self.assertIsNotNone(dependency)
        self.assertEqual(dependency.get('version_eq'), self.pins['xgc-zenoh'])
        self.assertIsNone(package.find("exec_depend[.='xgc-zenoh']"))
        tracker = package.find("build_depend[.='xgc-vrpn-zenoh-dev']")
        self.assertEqual(tracker.get("version_eq"), self.pins["xgc-vrpn-zenoh-dev"])
        self.assertIsNone(package.find("exec_depend[.='xgc-vrpn-zenoh-dev']"))
        self.assertIn('find_package(zenohc 1.10.2 EXACT CONFIG REQUIRED)', (ROOT/'CMakeLists.txt').read_text())
        self.assertIsNone(package.find("build_depend[.='fs150_description']"))
        self.assertIn("ros-noetic-xgc-fs150-description", (ROOT/".xgc2/scripts/sdk-version.sh").read_text())
