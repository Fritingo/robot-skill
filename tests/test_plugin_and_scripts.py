"""Unit tests for the robot-infra-ros-isaac plugin and its scripts (standard library only).

Run:  python -m unittest discover -s tests -v
"""
import contextlib
import importlib.util
import io
import json
import os
import socket
import struct
import tempfile
import textwrap
import threading
import unittest
import zlib
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLUGIN = os.path.join(ROOT, "plugins", "robot-infra-ros-isaac")
SCRIPTS = os.path.join(PLUGIN, "skills", "robot-infra-ros-isaac", "scripts")
EXAMPLES = os.path.join(PLUGIN, "skills", "isaac-sim-workflow-qa", "examples")


def load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SCRIPTS, name + ".py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


validate = load("validate_isaac_ros")
preflight = load("env_preflight")
remote = load("isaac_remote_client")
probe = load("ros2_live_probe")


def call_main(mod, argv):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(io.StringIO()):
        rc = mod.main(argv)
    return rc, buf.getvalue()


def codes(findings, severity=None):
    return {f["code"] for f in findings if severity is None or f["severity"] == severity}


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(textwrap.dedent(text))
    return path


def make_png(path, width, height, value, ctype=2):
    bpp = {2: 3, 6: 4}[ctype]
    raw = b"".join(b"\x00" + bytes([value]) * (width * bpp) for _ in range(height))

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

    data = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, ctype, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
    with open(path, "wb") as fh:
        fh.write(data)


GOOD_HEAD = '''
    import os, signal
    from isaacsim import SimulationApp
    app_ = SimulationApp({"headless": True, "width": 640, "height": 480,
                          "extra_args": ["--portable-root", os.environ.get("ISAAC_KIT_PORTABLE_ROOT", "")]})
'''


class PluginAndExamples(unittest.TestCase):
    def test_plugin_bundle_is_valid(self):
        self.assertEqual(validate.check_plugin(PLUGIN), [])

    def test_examples_clean(self):
        for name in ("standalone_ros2_sim.py", "multi_robot_ros2_bridge.py"):
            self.assertEqual(validate.check_script(os.path.join(EXAMPLES, name)), [], name)

    def test_cli_exit_codes(self):
        rc, _ = call_main(validate, ["--plugin-dir", PLUGIN])
        self.assertEqual(rc, 0)
        rc, _ = call_main(validate, [])
        self.assertEqual(rc, 2)
        rc, _ = call_main(validate, ["--script", os.path.join(ROOT, "missing.py")])
        self.assertEqual(rc, 2)

    def test_bad_plugin_bundle(self):
        with tempfile.TemporaryDirectory() as d:
            write(os.path.join(d, "plugin.json"), '{"name": "Bad Name", "description": "x", "extra": 1, "logo": "nope.svg"}')
            write(os.path.join(d, "rules", "AGENTS.md"), "---\nx: y\n---\nrule\n")
            write(os.path.join(d, "skills", "alpha", "SKILL.md"),
                  "---\nname: beta\ndescription: d\n---\n[x](../../../outside.md)\n[y](missing.md)\n")
            found = codes(validate.check_plugin(d))
        for c in ("unknown-key", "bad-name", "bad-logo", "rules-frontmatter", "skill-name", "link-escape", "broken-link"):
            self.assertIn(c, found)


class ScriptChecks(unittest.TestCase):
    def check(self, body):
        with tempfile.TemporaryDirectory() as d:
            return validate.check_script(write(os.path.join(d, "s.py"), body))

    def test_deprecated_and_hardcoded(self):
        f = self.check('''
            from omni.isaac.core import World
            A = "/home/dio/data"
            B = "s3://bucket/x"
            C = "192.168.1.5"
            D = "omni.isaac.ros2_bridge.ROS2PublishClock"
        ''')
        self.assertTrue({"deprecated-namespace", "hardcoded-path", "cloud-url", "hardcoded-ip"} <= codes(f, "error"))

    def test_docstring_not_flagged(self):
        self.assertEqual(self.check('"""Never use omni.isaac.core or s3://x."""\nX = 1\n'), [])

    def test_loopback_ip_ok(self):
        self.assertEqual(self.check('HOST = "127.0.0.1"\n'), [])

    def test_missing_size_and_order(self):
        f = self.check('''
            from isaacsim import SimulationApp
            import omni.usd
            app = SimulationApp({"headless": True})
        ''')
        self.assertIn("simapp-size", codes(f, "error"))
        self.assertIn("import-before-simapp", codes(f, "error"))

    def test_warnings(self):
        f = self.check('''
            from isaacsim import SimulationApp
            app = SimulationApp({"headless": True, "width": 8, "height": 8, "renderer": "PathTracing"})
            node = "isaacsim.ros2.bridge.ROS2PublishClock"
            app.close()
        ''')
        self.assertTrue({"portable-root", "no-lights", "pathtracing", "playback-tick", "close-guard"} <= codes(f, "warn"))

    def test_physics_only_needs_no_lights(self):
        f = self.check(GOOD_HEAD.replace('"headless": True,', '"headless": True, "renderer": None,'))
        self.assertNotIn("no-lights", codes(f))

    def test_blocking_spin(self):
        f = self.check('''
            import rclpy
            class N:
                def __init__(self):
                    self.create_subscription(None, "t", self.on_msg, 10)
                def on_msg(self, msg):
                    rclpy.spin_until_future_complete(self, None)
                def other_callback(self):
                    rclpy.spin_once(self)
        ''')
        self.assertEqual(sum(1 for x in f if x["code"] == "blocking-spin"), 2)

    def test_scan_ranges(self):
        f = self.check("from sensor_msgs.msg import LaserScan\ndef f(m):\n    return min(m.ranges)\n")
        self.assertIn("scan-ranges", codes(f, "warn"))

    def test_syntax_error(self):
        self.assertIn("unreadable", codes(self.check("def (:\n"), "error"))


class RosWorkspaceChecks(unittest.TestCase):
    def test_install_rules_and_qos(self):
        with tempfile.TemporaryDirectory() as d:
            pkg = os.path.join(d, "pkg")
            write(os.path.join(pkg, "package.xml"), "<package/>")
            write(os.path.join(pkg, "setup.py"), "setup(name='pkg', data_files=[])\n")
            write(os.path.join(pkg, "launch", "nav.launch.py"), "# nav2 bringup\n")
            write(os.path.join(pkg, "pkg", "pub.py"),
                  "def f(n):\n    n.create_publisher(String, 'chatter', qos_profile_sensor_data)\n")
            write(os.path.join(pkg, "pkg", "sub.py"),
                  "def f(n):\n    n.create_subscription(String, 'chatter', cb, 10)\n"
                  "    n.create_subscription(String, 'late', cb, 10)\n")
            write(os.path.join(pkg, "pkg", "pub2.py"),
                  "def f(n):\n    n.create_publisher(String, 'late', QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL))\n")
            f = validate.check_ros_ws(d)
        self.assertIn("install-rules", codes(f, "error"))
        self.assertIn("qos-incompatible", codes(f, "error"))
        self.assertIn("use-sim-time", codes(f, "warn"))
        self.assertIn("qos-late-joiner", codes(f, "warn"))

    def test_no_packages(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertIn("no-packages", codes(validate.check_ros_ws(d)))


class ImageChecks(unittest.TestCase):
    def test_black_vs_bright(self):
        with tempfile.TemporaryDirectory() as d:
            black, bright, rgba = (os.path.join(d, n) for n in ("b.png", "w.png", "a.png"))
            make_png(black, 8, 8, 0)
            make_png(bright, 8, 8, 200)
            make_png(rgba, 4, 4, 120, ctype=6)
            self.assertIn("image-black", codes(validate.check_image(black), "error"))
            self.assertEqual(codes(validate.check_image(bright), "error"), set())
            stats = validate.decode_png(rgba)
            self.assertEqual((stats["width"], stats["height"], stats["mean_rgb"]), (4, 4, 120.0))
            bad = os.path.join(d, "x.png")
            write(bad, "not a png")
            self.assertIn("image-unreadable", codes(validate.check_image(bad), "error"))


class Preflight(unittest.TestCase):
    def run_pf(self, tier_mb, vulkan="deviceName = NVIDIA RTX PRO 6000", carb=True, portable=True):
        with tempfile.TemporaryDirectory() as d:
            write(os.path.join(d, "opt/isaac-sim/isaac-sim.sh"), "#!/bin/sh\n")
            if portable:
                write(os.path.join(d, "opt/isaac-sim/kit/portable.txt"), "x")
            os.makedirs(os.path.join(d, "opt/isaac-sim-assets/Isaac"))
            os.makedirs(os.path.join(d, "opt/isaac-sim-assets/NVIDIA"))
            os.makedirs(os.path.join(d, "dev/shm"))
            if carb:
                write(os.path.join(d, "dev/shm/carb-1"), "x")

            def runner(cmd, timeout):
                if cmd[:2] == ["nvidia-smi", "-L"]:
                    return 0, "GPU 0: NVIDIA RTX PRO 6000 (UUID: x)\n  MIG 1g.24gb+gfx Device 0: (UUID: y)\n"
                if cmd[0] == "nvidia-smi":
                    return 0, f"{tier_mb}, 100, {tier_mb - 100}\n"
                if cmd[0] == "vulkaninfo":
                    return 0, vulkan
                return 1, ""

            env = {"HOME": d, "ROS_DISTRO": "jazzy", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
                   "ROS_DOMAIN_ID": "11", "AMENT_PREFIX_PATH": "/opt/ros/jazzy", "USER": "ubuntu",
                   "STATE_DIR": os.path.join(d, "nobridge")}
            return preflight.collect_preflight(
                env=env, fs_root=d, runner=runner,
                which=lambda t: f"/usr/bin/{t}" if t in ("nvidia-smi", "vulkaninfo", "launch-isaac-sim", "ros2") else None,
                probe_remote=lambda h, p: False)

    def test_mig_tiers_and_issues(self):
        r = self.run_pf(24576)
        self.assertEqual(r["gpu"]["tier"], "24gb")
        self.assertTrue(r["gpu"]["has_gfx_hint"])
        self.assertTrue(r["environment"]["is_robot_infra_pod"])
        self.assertTrue(r["storage"]["isaac_sim"]["portable_txt"])
        self.assertTrue(r["storage"]["assets"]["has_isaac_dir"] and r["storage"]["assets"]["has_nvidia_dir"])
        found = {i["code"] for i in r["issues"]}
        self.assertTrue({"portable_txt", "stale_carb_shm"} <= found)
        self.assertEqual(self.run_pf(49140)["gpu"]["tier"], "48gb")
        self.assertEqual(self.run_pf(97887)["gpu"]["tier"], "96gb")

    def test_no_vulkan_nvidia_is_error(self):
        r = self.run_pf(24576, vulkan="deviceName = llvmpipe")
        self.assertIn("no_vulkan_nvidia", {i["code"] for i in r["issues"] if i["severity"] == "error"})

    def test_schema(self):
        r = self.run_pf(24576, carb=False, portable=False)
        for key in ("environment", "tools", "gpu", "storage", "ros2", "isaac_remote", "issues", "next_actions"):
            self.assertIn(key, r)
        json.dumps(r)

    def test_helpers(self):
        self.assertTrue(preflight.vulkan_has_nvidia("deviceName = NVIDIA X"))
        self.assertFalse(preflight.vulkan_has_nvidia("deviceName = llvmpipe"))
        self.assertEqual(preflight.tier_for_mb(None), None)


class RemoteClient(unittest.TestCase):
    def test_rejects_non_loopback(self):
        rc, out = call_main(remote, ["--host", "10.1.2.3", "health"])
        self.assertEqual(rc, 2)
        self.assertIn("refusing non-loopback", out)

    def test_loopback_detection(self):
        for h in ("127.0.0.1", "localhost", "::1"):
            self.assertTrue(remote.is_loopback(h))
        self.assertFalse(remote.is_loopback("192.168.0.2"))

    def test_dry_run(self):
        rc, out = call_main(remote, ["--dry-run", "sim-control", "--action", "play"])
        data = json.loads(out)
        self.assertEqual(rc, 0)
        self.assertTrue(data["dry_run"])
        self.assertIn("tl.play()", data["payload"])
        rc, out = call_main(remote, ["--dry-run", "health"])
        self.assertEqual(json.loads(json.loads(out)["payload"]), {"introspect": "status"})

    def test_round_trip(self):
        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        port = server.getsockname()[1]
        seen = {}

        def serve():
            conn, _ = server.accept()
            data = b""
            while True:
                chunk = conn.recv(4096)
                if not chunk:
                    break
                data += chunk
            seen["payload"] = data.decode()
            conn.sendall(json.dumps({"status": "ok", "output": "hi"}).encode())
            conn.close()

        t = threading.Thread(target=serve)
        t.start()
        try:
            rc, out = call_main(remote, ["--port", str(port), "--timeout", "5", "eval", "--code", "print(1)"])
        finally:
            t.join(5)
            server.close()
        self.assertEqual(rc, 0)
        self.assertEqual(json.loads(out)["output"], "hi")
        self.assertEqual(seen["payload"], "print(1)")

    def test_connection_refused(self):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        rc, out = call_main(remote, ["--port", str(port), "--timeout", "1", "health"])
        self.assertEqual(rc, 1)
        self.assertEqual(json.loads(out)["status"], "error")


QOS_BAD = """Type: sensor_msgs/msg/LaserScan

Publisher count: 1

Node name: sim
Node namespace: /
QoS profile:
  Reliability: BEST_EFFORT
  Durability: VOLATILE

Subscription count: 1

Node name: nav
QoS profile:
  Reliability: RELIABLE
  Durability: VOLATILE
"""


class LiveProbe(unittest.TestCase):
    def test_qos_analysis(self):
        r = probe.analyze_qos_info(QOS_BAD)
        self.assertFalse(r["compatible"])
        self.assertEqual(r["issues"][0]["code"], "qos-incompatible")
        ok = probe.analyze_qos_info(QOS_BAD.replace("BEST_EFFORT", "RELIABLE"))
        self.assertTrue(ok["compatible"])
        late = probe.analyze_qos_info(QOS_BAD.replace("BEST_EFFORT", "RELIABLE").replace(
            "Durability: VOLATILE\n\nSubscription", "Durability: TRANSIENT_LOCAL\n\nSubscription"))
        self.assertIn("qos-late-joiner", {i["code"] for i in late["issues"]})

    def test_parse_clock_and_advance(self):
        self.assertEqual(probe.parse_clock("clock:\n  sec: 12\n  nanosec: 500000000\n"), 12.5)
        self.assertIsNone(probe.parse_clock("nothing"))
        samples = iter(["clock:\n  sec: 1\n  nanosec: 0\n", "clock:\n  sec: 2\n  nanosec: 0\n"])
        with mock.patch.object(probe, "run_cmd", side_effect=lambda c, t: (0, next(samples), False)), \
                mock.patch.object(probe.time, "sleep"):
            rc, out = call_main(probe, ["clock-check"])
        self.assertEqual(rc, 0)
        self.assertTrue(json.loads(out)["advancing"])
        frozen = iter(["clock:\n  sec: 1\n  nanosec: 0\n"] * 2)
        with mock.patch.object(probe, "run_cmd", side_effect=lambda c, t: (0, next(frozen), False)), \
                mock.patch.object(probe.time, "sleep"):
            rc, out = call_main(probe, ["clock-check"])
        self.assertEqual(rc, 1)
        self.assertFalse(json.loads(out)["advancing"])

    def test_run_cmd_times_out(self):
        import sys
        rc, out, timed_out = probe.run_cmd([sys.executable, "-c", "import time; time.sleep(30)"], 0.5)
        self.assertTrue(timed_out)
        self.assertEqual(rc, 124)

    def test_safe_move_dry_run_clamps_and_stops(self):
        with mock.patch.dict(os.environ, {"STATE_DIR": os.path.join(tempfile.gettempdir(), "no-such-bridge-dir")}):
            rc, out = call_main(probe, ["safe-move", "--linear-x", "2.0", "--angular-z", "-5", "--duration", "2",
                                        "--dry-run"])
        data = json.loads(out)
        self.assertEqual(rc, 0)
        self.assertTrue(data["clamped"])
        self.assertEqual((data["linear_x"], data["angular_z"]), (0.5, -1.0))
        self.assertIn("--times", data["commands"][0])
        self.assertIn(probe.ZERO_TWIST, data["commands"][-1])

    def test_safe_move_rejects_bad_duration(self):
        rc, out = call_main(probe, ["safe-move", "--linear-x", "0.1", "--duration", "11", "--dry-run"])
        self.assertEqual(rc, 1)
        self.assertTrue(json.loads(out)["refused"])

    def test_safe_move_refuses_active_external_bridge(self):
        with tempfile.TemporaryDirectory() as d:
            write(os.path.join(d, "meta.env"), "MODE=connect\nTARGET=wss://peer/zenoh\nALLOW=/x\n")
            write(os.path.join(d, "bridge.pid"), str(os.getpid()))
            with mock.patch.dict(os.environ, {"STATE_DIR": d}):
                rc, out = call_main(probe, ["safe-move", "--linear-x", "0.1", "--duration", "1", "--dry-run"])
                self.assertEqual(rc, 1)
                self.assertTrue(json.loads(out)["refused"])
                rc, out = call_main(probe, ["safe-move", "--linear-x", "0.1", "--duration", "1", "--dry-run",
                                            "--allow-bridged-actuation"])
                self.assertEqual(rc, 0)

    def test_safe_move_always_stops_when_move_fails(self):
        calls = []

        def fake(cmd, timeout):
            calls.append(cmd)
            return (1 if "--times" in cmd else 0), "", False

        with mock.patch.dict(os.environ, {"STATE_DIR": os.path.join(tempfile.gettempdir(), "no-such-bridge-dir")}), \
                mock.patch.object(probe, "run_cmd", side_effect=fake):
            rc, out = call_main(probe, ["safe-move", "--linear-x", "0.1", "--duration", "1"])
        self.assertEqual(rc, 1)
        self.assertIn(probe.ZERO_TWIST, calls[-1])

    def test_stop_dry_run(self):
        rc, out = call_main(probe, ["stop", "--dry-run"])
        self.assertEqual(rc, 0)
        self.assertIn(probe.ZERO_TWIST, json.loads(out)["commands"][0])


class RepoHygieneAndDocs(unittest.TestCase):
    def test_lf_line_endings_on_scripts(self):
        bad = []
        for d, _dirs, files in os.walk(ROOT):
            if ".git" in d or "dist" in d or "__pycache__" in d:
                continue
            for f in files:
                if f.endswith((".sh", ".py")):
                    p = os.path.join(d, f)
                    with open(p, "rb") as fh:
                        if b"\r\n" in fh.read():
                            bad.append(p)
        self.assertEqual(bad, [], f"CRLF found in {bad}")

    def test_offline_html_docs_airgap_and_sync(self):
        p1 = os.path.join(ROOT, "project-overview.html")
        p2 = os.path.join(ROOT, "docs", "index.html")
        self.assertTrue(os.path.isfile(p1))
        self.assertTrue(os.path.isfile(p2))
        c1 = open(p1, encoding="utf-8").read()
        c2 = open(p2, encoding="utf-8").read()
        self.assertEqual(c1, c2)
        self.assertIn("<!DOCTYPE html>", c1)
        self.assertNotIn("<script src=\"http", c1.lower())
        self.assertNotIn("<link href=\"http", c1.lower())

    def test_no_secrets_committed(self):
        hits = []
        for d, _dirs, files in os.walk(ROOT):
            if ".git" in d or "dist" in d or "__pycache__" in d:
                continue
            for f in files:
                p = os.path.join(d, f)
                try:
                    txt = open(p, encoding="utf-8", errors="ignore").read()
                except OSError:
                    continue
                if ("ghp" + "_") in txt:
                    hits.append(p)
        self.assertEqual(hits, [], f"Potential PAT found in {hits}")


if __name__ == "__main__":
    unittest.main()
