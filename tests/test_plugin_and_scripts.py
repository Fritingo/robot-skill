"""Unit tests for the robot-infra v3.4.0 plugin and its scripts (standard library only).

Run:  python3 -W error::ResourceWarning -m unittest discover -s tests -v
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
PLUGIN = os.path.join(ROOT, "plugins", "robot-infra")
SKILLS = os.path.join(PLUGIN, "skills")


def load(skill, name):
    path = os.path.join(SKILLS, skill, "scripts", name + ".py")
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


validate = load("robot-infra-orchestrator", "validate_isaac_ros")
preflight = load("robot-infra-orchestrator", "env_preflight")
remote = load("isaac-sim-scene-sim", "isaac_remote_client")
blender = load("blender-mcp-usd", "blender_mcp_client")
probe = load("ros2-isaac-bridge-ops", "ros2_live_probe")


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
    EXPECTED_SKILLS = (
        "robot-infra-orchestrator",
        "blender-mcp-usd",
        "bob-cad-physics",
        "isaac-sim-scene-sim",
        "isaac-sim-autonomy-sdg",
        "ros2-isaac-bridge-ops",
        "robot-infra-troubleshooting",
    )

    def test_plugin_bundle_is_valid(self):
        self.assertEqual(validate.check_plugin(PLUGIN), [])

    def test_all_six_skills_exist_and_sized(self):
        for skill in self.EXPECTED_SKILLS:
            p = os.path.join(SKILLS, skill, "SKILL.md")
            self.assertTrue(os.path.isfile(p), f"Missing {p}")
            with open(p, encoding="utf-8") as fh:
                txt = fh.read()
            self.assertTrue(txt.startswith("---\n"), f"{skill} missing frontmatter")
            self.assertLessEqual(len(txt.splitlines()), 220, f"{skill} > 220 lines")
            self.assertLessEqual(len(txt.encode("utf-8")), 12000, f"{skill} > 12000 bytes")

    def test_examples_clean(self):
        for skill, name in (
            ("isaac-sim-scene-sim", "standalone_ros2_sim.py"),
            ("isaac-sim-autonomy-sdg", "headless_sdg_capture.py"),
            ("ros2-isaac-bridge-ops", "multi_robot_ros2_bridge.py"),
        ):
            self.assertEqual(validate.check_script(os.path.join(SKILLS, skill, "examples", name)), [], name)
        self.assertEqual(
            validate.check_blender_script(os.path.join(SKILLS, "blender-mcp-usd", "examples", "build_2dof_arm_usd.py")),
            [],
        )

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

    def test_blender_script_checks(self):
        with tempfile.TemporaryDirectory() as d:
            bad = write(os.path.join(d, "bad_blender.py"), '''
                import bpy
                P = "/home/dio/model.usd"
                bpy.ops.wm.usd_export(filepath="/tmp/out.usd", export_materials=False)
            ''')
            bad = write(os.path.join(d, "bad_blender.py"), '''
                import bpy
                bpy.ops.wm.usd_export(filepath="/home/dio/out.usd", export_materials=False)
                bpy.context.scene.unit_settings.scale_length = 0.01
            ''')
            f = validate.check_blender_script(bad)
            self.assertIn("hardcoded-path", codes(f, "error"))
            self.assertIn("blender-no-materials", codes(f))
            self.assertIn("blender-no-apply-transform", codes(f))
            self.assertIn("blender-no-collision-proxy", codes(f))
            self.assertIn("blender-non-meter", codes(f))

            good = write(os.path.join(d, "good_blender.py"), '''
                import os
                import bpy
                # COL_Collision proxy
                bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
                bpy.ops.wm.usd_export(filepath=os.path.join("/tmp", "out.usd"), export_materials=True)
            ''')
            self.assertEqual(validate.check_blender_script(good), [])
            rc, _ = call_main(validate, ["--blender-script", good, "--strict"])
            self.assertEqual(rc, 0)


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
            os.makedirs(os.path.join(d, "opt/isaac-assets/Isaac"))
            os.makedirs(os.path.join(d, "opt/isaac-assets/NVIDIA"))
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

            os.makedirs(os.path.join(d, "etc/ros"), exist_ok=True)
            write(os.path.join(d, "etc/ros/fastdds-localhost.xml"), "<profiles/>")
            env = {"HOME": d, "ROS_DISTRO": "jazzy", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
                   "ROS_DOMAIN_ID": "11", "AMENT_PREFIX_PATH": "/opt/ros/jazzy", "USER": "dev",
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
        self.assertEqual(preflight.tier_for_mb(16376), "16gb")
        self.assertEqual(preflight.tier_for_mb(8192), "sub-12gb")

    def test_fastdds_default_blender_and_fallback(self):
        with tempfile.TemporaryDirectory() as d:
            write(os.path.join(d, "mnt/shared/isaac-sim-6.2/isaac-sim.sh"), "#!/bin/sh\n")
            write(os.path.join(d, "etc/ros/fastdds.xml"), "<dds/>")
            os.makedirs(os.path.join(d, "dev/shm"))
            os.makedirs(os.path.join(d, "etc/ros"), exist_ok=True)
            write(os.path.join(d, "etc/ros/fastdds-localhost.xml"), "<profiles/>")
            env = {
                "HOME": d,
                "ROS_DISTRO": "jazzy",
                "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                "FASTRTPS_DEFAULT_PROFILES_FILE": "/etc/ros/fastdds.xml",
                "FASTDDS_DEFAULT_PROFILES_FILE": "/etc/ros/fastdds-localhost.xml",
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
                "AMENT_PREFIX_PATH": "/opt/ros/jazzy",
                "USER": "dev",
            }
            r = preflight.collect_preflight(
                env=env,
                fs_root=d,
                runner=lambda cmd, t: (0, "deviceName = NVIDIA RTX PRO 6000") if cmd[0] == "vulkaninfo" else (1, ""),
                which=lambda t: f"/usr/bin/{t}" if t in ("blender", "blender-mcp-launch", "ros2") else None,
                probe_remote=lambda h, p: p == 9876,
            )
        self.assertEqual(r["ros2"]["rmw"], "rmw_fastrtps_cpp")
        self.assertEqual(r["ros2"]["fastdds_default_profiles_file"], "/etc/ros/fastdds-localhost.xml")
        self.assertTrue(r["ros2"]["fastdds_localhost_xml"])
        self.assertEqual(r["ros2"]["discovery_range"], "SUBNET")
        self.assertTrue(r["storage"]["isaac_sim"]["exists"])
        self.assertTrue(r["tools"]["blender"])
        self.assertTrue(r["tools"]["blender-mcp-launch"])
        self.assertTrue(r["blender_mcp"]["open"])
        self.assertNotIn("no_fastdds_profile", {i["code"] for i in r["issues"]})

    def test_v3_security_and_fastdds_warnings(self):
        with tempfile.TemporaryDirectory() as d:
            sa_dir = os.path.join(d, "var/run/secrets/kubernetes.io/serviceaccount")
            os.makedirs(sa_dir, exist_ok=True)
            write(os.path.join(sa_dir, "token"), "fake-sa-token")
            os.makedirs(os.path.join(d, "etc/ros"), exist_ok=True)
            write(os.path.join(d, "etc/ros/fastdds.xml"), "<profiles/>")
            os.makedirs(os.path.join(d, "etc/ros"), exist_ok=True)
            write(os.path.join(d, "etc/ros/fastdds-localhost.xml"), "<profiles/>")
            env = {
                "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                "FASTDDS_DEFAULT_PROFILES_FILE": "/etc/ros/fastdds.xml",
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
                "SELKIES_ENABLE_INTERPOSERS": "1",
                "LD_PRELOAD": "/usr/lib/selkies_joystick_interposer.so",
            }
            r = preflight.collect_preflight(
                env=env,
                fs_root=d,
                runner=lambda cmd, t: (0, "deviceName = NVIDIA RTX PRO 6000") if cmd[0] == "vulkaninfo" else (1, ""),
                which=lambda t: None,
                probe_remote=lambda h, p: p in (8226, 9876),
            )
        issue_codes = {i["code"] for i in r["issues"]}
        self.assertIn("legacy_fastdds_xml", issue_codes)
        self.assertIn("legacy_discovery_localhost", issue_codes)
        self.assertIn("selkies_interposers_enabled", issue_codes)
        self.assertIn("k8s_sa_token_present", issue_codes)
        self.assertTrue(r["isaac_remote"]["open"])
        self.assertTrue(r["blender_mcp"]["open"])

    def test_ffmpeg_and_podman_single_uid_tun_checks(self):
        with tempfile.TemporaryDirectory() as d:
            r_empty = preflight.collect_preflight(
                env={},
                fs_root=d,
                runner=lambda cmd, t: (1, ""),
                which=lambda t: f"/usr/bin/{t}" if t == "ffmpeg" else None,
                probe_remote=lambda h, p: False,
            )
            self.assertTrue(r_empty["tools"]["ffmpeg"])
            self.assertTrue(r_empty["environment"]["single_uid_mode"])
            self.assertFalse(r_empty["environment"]["tun_device_present"])

            os.makedirs(os.path.join(d, "etc"), exist_ok=True)
            write(os.path.join(d, "etc/subuid"), "dev:100000:65536\n")
            os.makedirs(os.path.join(d, "dev/net"), exist_ok=True)
            write(os.path.join(d, "dev/net/tun"), "")
            r_present = preflight.collect_preflight(
                env={},
                fs_root=d,
                runner=lambda cmd, t: (1, ""),
                which=lambda t: None,
                probe_remote=lambda h, p: False,
            )
            self.assertFalse(r_present["tools"]["ffmpeg"])
            self.assertFalse(r_present["environment"]["single_uid_mode"])
            self.assertTrue(r_present["environment"]["tun_device_present"])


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
        for sub, args, needle in (
            ("open-stage", ["--usd", "/tmp/scene.usd"], "open_stage"),
            ("prim-info", ["--prim", "/World/Robot"], "/World/Robot"),
            ("set-asset-root", ["--path", "/opt/isaac-assets"], "asset_root"),
            ("console-log", ["--lines", "20"], "20"),
        ):
            rc, out = call_main(remote, ["--dry-run", sub, *args])
            self.assertEqual(rc, 0, sub)
            self.assertIn(needle, json.loads(out)["payload"], sub)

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


class BlenderMcpClient(unittest.TestCase):
    def test_rejects_non_loopback(self):
        rc, out = call_main(blender, ["--host", "10.1.2.3", "health"])
        self.assertEqual(rc, 1)
        self.assertIn("loopback", out.lower())

    def test_dry_run_subcommands(self):
        for sub, args in (
            ("health", []),
            ("scene-info", []),
            ("exec", ["--code", "print(1)"]),
            ("export-usd", ["--out", "/tmp/arm.usd"]),
            ("run-headless", ["--script", "/tmp/build.py", "--blend", "/tmp/arm.blend"]),
        ):
            rc, out = call_main(blender, ["--dry-run", sub, *args])
            self.assertEqual(rc, 0, sub)
            data = json.loads(out)
            self.assertTrue(data["dry_run"], sub)

    def test_tcp_json_round_trip(self):
        server = socket.socket()
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        port = server.getsockname()[1]
        seen = {}

        def serve():
            conn, _ = server.accept()
            data = conn.recv(4096)
            seen["req"] = json.loads(data.decode())
            conn.sendall((json.dumps({"status": "success", "result": {"objects": []}}) + "\n").encode())
            conn.close()

        t = threading.Thread(target=serve)
        t.start()
        try:
            rc, out = call_main(blender, ["--port", str(port), "--timeout", "5", "scene-info"])
        finally:
            t.join(5)
            server.close()
        self.assertEqual(rc, 0)
        self.assertEqual(seen["req"]["type"], "get_scene_info")
        self.assertEqual(json.loads(out)["response"]["status"], "success")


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

    def test_joint_cmd_dry_run_and_external_bridge_refusal(self):
        with mock.patch.dict(os.environ, {"STATE_DIR": os.path.join(tempfile.gettempdir(), "no-such-bridge-dir")}):
            rc, out = call_main(probe, ["joint-cmd", "--names", "j1,j2", "--positions", "0.5,-0.5", "--dry-run"])
        self.assertEqual(rc, 0)
        data = json.loads(out)
        self.assertTrue(data["dry_run"])
        self.assertIn("sensor_msgs/msg/JointState", data["commands"][0])

        with tempfile.TemporaryDirectory() as d:
            write(os.path.join(d, "meta.env"), "MODE=connect\nTARGET=wss://peer/zenoh\nALLOW=/x\n")
            write(os.path.join(d, "bridge.pid"), str(os.getpid()))
            with mock.patch.dict(os.environ, {"STATE_DIR": d}):
                rc, out = call_main(probe, ["joint-cmd", "--names", "j1", "--positions", "0.1", "--dry-run"])
                self.assertEqual(rc, 1)
                self.assertTrue(json.loads(out)["refused"])

    def test_snapshot_includes_fastdds_env_keys(self):
        with mock.patch.object(probe, "run_cmd", return_value=(0, "", False)), \
                mock.patch.dict(os.environ, {
                    "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                    "FASTRTPS_DEFAULT_PROFILES_FILE": "/etc/ros/fastdds.xml",
                    "FASTDDS_DEFAULT_PROFILES_FILE": "/etc/ros/fastdds.xml",
                }):
            rc, out = call_main(probe, ["snapshot"])
        self.assertEqual(rc, 0)
        env = json.loads(out)["env"]
        self.assertEqual(env["RMW_IMPLEMENTATION"], "rmw_fastrtps_cpp")
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], "/etc/ros/fastdds.xml")
        self.assertEqual(env["FASTDDS_DEFAULT_PROFILES_FILE"], "/etc/ros/fastdds.xml")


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
        with open(p1, encoding="utf-8") as fh:
            c1 = fh.read()
        with open(p2, encoding="utf-8") as fh:
            c2 = fh.read()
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
                    with open(p, encoding="utf-8", errors="ignore") as fh:
                        txt = fh.read()
                except OSError:
                    continue
                if ("ghp" + "_") in txt:
                    hits.append(p)
        self.assertEqual(hits, [], f"Potential PAT found in {hits}")


if __name__ == "__main__":
    unittest.main()


def _load_val():
    import importlib.util
    p = os.path.join(PLUGIN, "skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py")
    spec = importlib.util.spec_from_file_location("validate_isaac_ros_v310", p)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class V310ProductionGates(unittest.TestCase):
    def test_image_mode_ui_vs_render(self) -> None:
        import struct, zlib
        val = _load_val()
        with tempfile.TemporaryDirectory() as td:
            png = os.path.join(td, "dark_ui.png")
            # 16x16 dark UI frame (RGB=15,15,15) -> fails render, passes ui
            row = b"\x00" + (b"\x0f\x0f\x0f" * 16)
            ihdr = struct.pack(">IIBBBBB", 16, 16, 8, 2, 0, 0, 0)
            idat = zlib.compress(row * 16)
            def chunk(t: bytes, b: bytes) -> bytes:
                return struct.pack(">I", len(b)) + t + b + struct.pack(">I", zlib.crc32(t + b) & 0xFFFFFFFF)
            with open(png, "wb") as fh:
                fh.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b""))
            self.assertEqual(val.check_image(png, mode="render")[1]["code"], "image-black")
            ui_codes = [f["code"] for f in val.check_image(png, mode="ui")]
            self.assertNotIn("image-black", ui_codes)

    def test_report_gate_catches_escape_and_broken_links(self) -> None:
        val = _load_val()
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, ".git"))
            os.makedirs(os.path.join(td, "doc"))
            rep = os.path.join(td, "doc", "rep.md")
            with open(rep, "w", encoding="utf-8") as fh:
                fh.write("[escape](../../outside.py)\n[missing](nope.png)\n")
            codes = {f["code"] for f in val.check_report(rep)}
            self.assertIn("report-link-escape", codes)
            self.assertIn("report-broken-link", codes)

    def test_blender_audit_code_and_bridge_script(self) -> None:
        with open(os.path.join(PLUGIN, "skills/blender-mcp-usd/scripts/blender_mcp_client.py"), encoding="utf-8") as fh:
            bmc = fh.read()
        self.assertIn("detached_links", bmc)
        self.assertIn("recommended_camera_distance_m", bmc)
        self.assertIn("ensure_lookup_table", bmc)
        with open(os.path.join(PLUGIN, "skills/ros2-isaac-bridge-ops/examples/bridge_verification.sh"), encoding="utf-8") as fh:
            bvs = fh.read()
        self.assertNotIn("{{.ServerVersion}}", bvs)


class V330InfraV3Alignment(unittest.TestCase):
    def test_plugin_version_is_330(self) -> None:
        with open(os.path.join(PLUGIN, "plugin.json"), encoding="utf-8") as fh:
            manifest = json.load(fh)
        self.assertEqual(manifest["version"], "3.4.0")

    def test_preflight_v3_b3_nas_xrdp_ssh_and_fastdds_shm(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "opt/isaac-assets/Isaac"))
            os.makedirs(os.path.join(d, "opt/isaac-assets/NVIDIA"))
            os.makedirs(os.path.join(d, "opt/robot-skills"))
            os.makedirs(os.path.join(d, "etc/containers"))
            write(os.path.join(d, "etc/containers/registries.conf"), 'unqualified-search-registries = ["registry.internal:5000"]\n')
            write(
                os.path.join(d, "etc/containers/storage.conf"),
                '[storage]\ndriver = "overlay"\nrunroot = "/run/user/1000/containers"\ngraphroot = "/home/dev/.local/share/containers/storage"\n',
            )
            os.makedirs(os.path.join(d, "etc/ros"))
            write(os.path.join(d, "etc/ros/fastdds-localhost.xml"), "<profiles/>")
            os.makedirs(os.path.join(d, "etc/xrdp"))
            write(os.path.join(d, "etc/xrdp/key.pem"), "static-bad")
            dyn_key = write(os.path.join(d, "run/user/1000/xrdp/key.pem"), "dyn")
            os.chmod(dyn_key, 0o644)
            os.makedirs(os.path.join(d, "dev/shm"))

            probed: list[int] = []

            def fake_probe(host: str, port: int) -> bool:
                probed.append(port)
                return port in (2299, 3390)

            env = {
                "HOME": d,
                "USER": "dev",
                "SSH_PORT": "2299",
                "SELKIES_ENABLE_HTTPS": "true",
                "ROS_FASTDDS_PROFILE": "shm",
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
                "ROS_DOMAIN_ID": "5",
            }
            r = preflight.collect_preflight(
                env=env, fs_root=d, runner=lambda cmd, t: (1, ""),
                which=lambda t: None, probe_remote=fake_probe,
            )
            self.assertNotIn("wayland_display", r["environment"])
            self.assertIn("rdp_ws", r["ports"])
            self.assertNotIn("xrdp_ws", r["ports"])
            self.assertEqual(r["ports"]["ssh"]["port"], 2299)
            self.assertTrue(r["ports"]["ssh"]["open"])
            self.assertTrue(r["ports"]["rdp_ws"]["open"])
            self.assertIn(2299, probed)
            self.assertEqual(r["storage"]["assets"]["path"], "/opt/isaac-assets")
            self.assertTrue(r["storage"]["robot_skills"]["exists"])
            self.assertTrue(r["storage"]["registries_conf"]["exists"])
            self.assertTrue(r["storage"]["storage_conf"]["b3_overlay"])
            self.assertEqual(r["ros2"]["fastdds_profile"], "shm")
            issue_codes = {i["code"] for i in r["issues"]}
            self.assertIn("static_xrdp_key_present", issue_codes)
            self.assertIn("xrdp_key_permissions", issue_codes)
            self.assertIn("selkies_https_enabled", issue_codes)
            self.assertIn("no_fastdds_shm_xml", issue_codes)
            user_root_issues = [i for i in r["issues"] if i["code"] == "user_root_unwritable"]
            self.assertTrue(user_root_issues)
            self.assertIn("/home/dev", user_root_issues[0]["fix"])
            self.assertNotIn("/home/ubuntu", user_root_issues[0]["fix"])

            # Mode 0600 dynamic key + no static key + fastdds-shm.xml clears those warnings
            os.unlink(os.path.join(d, "etc/xrdp/key.pem"))
            os.chmod(dyn_key, 0o600)
            write(os.path.join(d, "etc/ros/fastdds-shm.xml"), "<profiles/>")
            env["SELKIES_ENABLE_HTTPS"] = "false"
            r2 = preflight.collect_preflight(
                env=env, fs_root=d, runner=lambda cmd, t: (1, ""),
                which=lambda t: None, probe_remote=lambda h, p: False,
            )
            issue_codes2 = {i["code"] for i in r2["issues"]}
            for cleared in ("static_xrdp_key_present", "xrdp_key_permissions", "selkies_https_enabled", "no_fastdds_shm_xml"):
                self.assertNotIn(cleared, issue_codes2)

    def test_preflight_legacy_assets_fallback(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "opt/isaac-sim-assets/Isaac"))
            os.makedirs(os.path.join(d, "opt/isaac-sim-assets/NVIDIA"))
            r = preflight.collect_preflight(
                env={"HOME": d, "USER": "dev"}, fs_root=d,
                runner=lambda cmd, t: (1, ""), which=lambda t: None, probe_remote=lambda h, p: False,
            )
            self.assertEqual(r["storage"]["assets"]["path"], "/opt/isaac-sim-assets")
            self.assertTrue(r["storage"]["assets"]["exists"])

    def test_preflight_containers_mount_modes(self) -> None:
        # 1. Default robot-local-path PVC (local ext4 NVMe, persistent)
        with tempfile.TemporaryDirectory() as d:
            cdir = os.path.join(d, "home/dev/.local/share/containers")
            os.makedirs(cdir)
            write(
                os.path.join(d, "proc/self/mountinfo"),
                "10 1 0:50 /export/alice /home/dev rw - nfs4 10.0.0.1:/export/alice rw\n"
                "11 10 259:2 /pvc-abcd_robot-team-a_alice-containers /home/dev/.local/share/containers rw - ext4 /dev/nvme1n1 rw\n",
            )
            r = preflight.collect_preflight(
                env={"HOME": "/home/dev", "USER": "dev"}, fs_root=d,
                runner=lambda cmd, t: (1, ""), which=lambda t: None, probe_remote=lambda h, p: False,
            )
            cd = r["storage"]["containers_dir"]
            self.assertEqual(cd["backing_mode"], "local-pvc")
            self.assertEqual(cd["fstype"], "ext4")
            self.assertTrue(cd["dedicated_mount"])
            self.assertTrue(cd["persistent"])
            self.assertNotIn("containers_dir_on_nfs", {i["code"] for i in r["issues"]})

        # 2. Legacy B3 emptyDir fallback (ephemeral)
        with tempfile.TemporaryDirectory() as d:
            write(
                os.path.join(d, "proc/self/mountinfo"),
                "10 1 0:50 /export/alice /home/dev rw - nfs4 10.0.0.1:/export/alice rw\n"
                "12 10 259:1 /var/lib/kubelet/pods/u/volumes/kubernetes.io~empty-dir/podman-containers /home/dev/.local/share/containers rw - xfs /dev/nvme0n1 rw\n",
            )
            r = preflight.collect_preflight(
                env={"HOME": "/home/dev", "USER": "dev"}, fs_root=d,
                runner=lambda cmd, t: (1, ""), which=lambda t: None, probe_remote=lambda h, p: False,
            )
            cd = r["storage"]["containers_dir"]
            self.assertEqual(cd["backing_mode"], "emptyDir")
            self.assertEqual(cd["fstype"], "xfs")
            self.assertTrue(cd["dedicated_mount"])
            self.assertFalse(cd["persistent"])
            self.assertNotIn("containers_dir_on_nfs", {i["code"] for i in r["issues"]})

        # 3. Forbidden NFS mount -> error containers_dir_on_nfs
        with tempfile.TemporaryDirectory() as d:
            write(
                os.path.join(d, "proc/self/mountinfo"),
                "10 1 0:50 /export/alice /home/dev rw - nfs4 10.0.0.1:/export/alice rw\n",
            )
            r = preflight.collect_preflight(
                env={"HOME": "/home/dev", "USER": "dev"}, fs_root=d,
                runner=lambda cmd, t: (1, ""), which=lambda t: None, probe_remote=lambda h, p: False,
            )
            cd = r["storage"]["containers_dir"]
            self.assertEqual(cd["backing_mode"], "nfs")
            self.assertIn("containers_dir_on_nfs", {i["code"] for i in r["issues"] if i["severity"] == "error"})

    def test_report_gate_allows_fixed_dev_home_but_rejects_other_users(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            os.makedirs(os.path.join(td, ".git"))
            os.makedirs(os.path.join(td, "doc"))
            ok_rep = write(os.path.join(td, "doc", "ok.md"), "Keys live at `/home/dev/.ssh/host_keys`.\n")
            bad_rep = write(os.path.join(td, "doc", "bad.md"), "Workspace `/home/ubuntu/ws` and `/home/dio/repo`.\n")
            self.assertNotIn("report-hardcoded-path", codes(validate.check_report(ok_rep)))
            self.assertIn("report-hardcoded-path", codes(validate.check_report(bad_rep)))

    def test_live_probe_defaults_to_dev_and_tracks_fastdds_profile(self) -> None:
        self.assertIn("ROS_FASTDDS_PROFILE", probe.RUN_ENV_KEYS)
        with mock.patch.dict(os.environ, {}, clear=True):
            st = probe.bridge_state()
        self.assertEqual(st["state_dir"], "/tmp/ros-bridge-dev")

    def test_no_stale_v2_leftovers_in_plugin(self) -> None:
        forbidden = (
            "labwc",
            "strictUnprivileged",
            "cronjob-idle-reclaimer",
            "secret-ssh-hostkeys",
            "charts/robot-infra",
            "render-users.sh",
            "verify-helm-scope.sh",
            "/home/ubuntu",
            "/home/dio",
            "idleReclaim",
        )
        hits = []
        for d, _dirs, files in os.walk(PLUGIN):
            if "__pycache__" in d:
                continue
            for f in files:
                if not f.endswith((".md", ".py", ".sh", ".json")):
                    continue
                p = os.path.join(d, f)
                with open(p, encoding="utf-8", errors="ignore") as fh:
                    txt = fh.read()
                for token in forbidden:
                    if token in txt:
                        hits.append((os.path.relpath(p, ROOT), token))
        self.assertEqual(hits, [], f"Stale v2 leftovers found: {hits}")


class BobPhysicsGateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.mod = load("bob-cad-physics", "bob_physics_gate")

    def test_dry_run_pipe_and_kinematics(self) -> None:
        rc, out = call_main(self.mod, ["--pipe", "part.pipe", "--material", "brass", "--dry-run"])
        self.assertEqual(rc, 0)
        self.assertTrue(json.loads(out)["dry_run"])
        rc, out = call_main(self.mod, ["--check-kinematics", "traj.json", "--dry-run"])
        self.assertEqual(rc, 0)
        self.assertTrue(json.loads(out)["dry_run"])

    def test_validate_bob_eval_failures_and_inertials(self) -> None:
        good = {
            "parts": {
                "bolt": {
                    "watertight": True,
                    "volume": 1e-5,
                    "bbox_min": [0.0, 0.0, 0.0],
                    "bbox_max": [0.02, 0.02, 0.06],
                },
                "nut": {
                    "watertight": True,
                    "genus": 1,
                    "volume": 1e-5,
                    "bbox_min": [0.0, 0.0, 0.06],
                    "bbox_max": [0.02, 0.02, 0.08],
                },
            },
            "warnings": [],
        }
        self.assertEqual(
            self.mod.validate_bob_eval(good, expect_genus={"nut": 1}, contacts=[("nut", "bolt", 1e-3)]),
            [],
        )
        inertials = self.mod.compute_inertials(good["parts"], "brass")
        self.assertAlmostEqual(inertials["nut"]["mass_kg"], 8500.0 * 1e-5)
        self.assertGreater(inertials["nut"]["izz"], 0.0)

        bad = {
            "parts": {
                "nut": {
                    "watertight": False,
                    "components": 2,
                    "genus": 0,
                    "volume": 1e-5,
                    "bbox_min": [0.0, 0.0, 0.07],
                    "bbox_max": [0.02, 0.02, 0.09],
                }
            },
            "warnings": ["almost touch"],
        }
        errs = self.mod.validate_bob_eval(bad, expect_genus={"nut": 1})
        self.assertGreaterEqual(len(errs), 4)

    def test_check_kinematics_detects_floating_gripper_and_pitch_error(self) -> None:
        bad_traj = {
            "timesteps": [
                {
                    "t": 0.0,
                    "link_detach_m": 0.005,
                    "grasped": True,
                    "nut_socket_error_m": 0.002,
                    "z": 0.05,
                    "z0": 0.05,
                    "pitch": 0.003,
                    "theta_rad": 2.0 * 3.141592653589793,
                    "coaxial_error_m": 0.002,
                    "min_z": -0.001,
                }
            ]
        }
        errs = self.mod.validate_kinematics(bad_traj)
        self.assertEqual(len(errs), 5)

        good_traj = {
            "timesteps": [
                {
                    "t": 0.0,
                    "link_detach_m": 0.0,
                    "grasped": True,
                    "nut_socket_error_m": 0.0,
                    "z": 0.047,
                    "z0": 0.05,
                    "pitch": 0.003,
                    "theta_rad": 2.0 * 3.141592653589793,
                    "coaxial_error_m": 0.0,
                    "min_z": 0.0,
                }
            ]
        }
        self.assertEqual(self.mod.validate_kinematics(good_traj), [])
