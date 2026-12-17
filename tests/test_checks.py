"""Controlli pre-sessione: lettura di rete, USB, versione FRI e qualita' dei YAML di calibrazione (nessun dispositivo)."""

import unittest

import numpy as np

from pipeline.real import checks as c

IP_OUTPUT = """1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever preferred_lft forever
2: eth0    inet 172.19.139.7/20 brd 172.19.143.255 scope global eth0\\       valid_lft forever
5: eth1    inet 192.168.10.11/24 scope global eth1\\       valid_lft forever
"""


def intrinsics(rms=0.31, views=22, fx=647.0, fy=646.2, cx=646.3, cy=378.8, w=1280, h=720):
    """Same layout as scripts/container/calibrate_camera.py writes (CameraInfo-like YAML)."""
    return {"image_width": w, "image_height": h, "camera_matrix": {"rows": 3, "cols": 3, "data": [fx, 0, cx, 0, fy, cy, 0, 0, 1]},
            "distortion_model": "plumb_bob", "distortion_coefficients": {"rows": 1, "cols": 5, "data": [-0.05, 0.06, 0, 0, -0.02]},
            "calibration": {"rms_reprojection_error_px": rms, "views": views, "calibrated_at": "2026-12-01T10:00:00"}}


def handeye(**override):
    t = np.eye(4)
    t[:3, :3] = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]
    t[:3, 3] = [0.6, 0.0, 0.9]
    data = {"T_base_color_optical": t.tolist(), "base_frame": "lbr_link_0", "camera_frame": "camera_color_optical_frame",
            "flange_frame": "lbr_link_ee", "poses": 14, "reprojection_rms_px": 0.31, "leave_one_out_centre_median_mm": 1.2,
            "leave_one_out_centre_max_mm": 3.4, "fit_passed": True, "verified_on_new_poses": True, "verification_poses": 6,
            "verification_centre_median_mm": 1.8, "verification_centre_max_mm": 4.0}
    data.update(override)
    return data


def statuses(checks):
    return {k.name: k.status for k in checks}


class ParserTests(unittest.TestCase):
    def test_ip_addresses(self):
        addrs = c.parse_ipv4(IP_OUTPUT)
        self.assertEqual(addrs["eth1"], ["192.168.10.11/24"])
        self.assertIn("eth0", addrs)

    def test_udp_port(self):
        ss = ("State Recv-Q Send-Q Local Address:Port Peer Address:Port Process\n"
              'UNCONN 0 0 0.0.0.0:30200 0.0.0.0:* users:(("lbr_fri_ros2",pid=1,fd=9))\n')
        self.assertTrue(c.udp_port_in_use(ss, 30200))
        self.assertFalse(c.udp_port_in_use(ss.replace("30200", "5353"), 30200))
        self.assertFalse(c.udp_port_in_use("State Recv-Q\n", 30200))

    def test_ping(self):
        self.assertEqual(c.ping_received("3 packets transmitted, 3 received, 0% packet loss, time 2003ms"), 3)
        self.assertEqual(c.ping_received("3 packets transmitted, 0 received, 100% packet loss, time 2050ms"), 0)
        self.assertEqual(c.ping_received("ping: connect: Network is unreachable"), 0)

    def test_realsense_on_usb(self):
        lsusb = ("Bus 001 Device 002: ID 8086:0b5c Intel Corp. Intel(R) RealSense(TM) Depth Camera 455\n"
                 "Bus 001 Device 003: ID 0b95:1790 ASIX Electronics Corp. AX88179 Gigabit Ethernet\n")
        self.assertEqual(len(c.realsense_devices(lsusb)), 1)
        self.assertEqual(c.realsense_devices("Bus 001 Device 003: ID 0b95:1790 ASIX\n"), [])

    def test_fri_version_from_the_driver_config(self):
        text = "hardware:\n  fri_client_sdk:\n    major_version: 1\n    minor_version: 16\n"
        self.assertEqual(c.fri_version(text), (1, 16))
        self.assertIsNone(c.fri_version("nothing here"))

    def test_ollama_models(self):
        self.assertEqual(c.ollama_models({"models": [{"name": "qwen3.5:9b"}, {"name": "qwen3.5:4b"}]}), ["qwen3.5:9b", "qwen3.5:4b"])


class SharedMemoryTests(unittest.TestCase):
    def test_container_without_ipc_host_is_a_fail(self):
        result = c.shared_memory(64, 15)
        self.assertEqual(result.status, c.FAIL)
        self.assertIn("--ipc host", result.detail)
        self.assertIn("docker_shell.sh", result.fix)

    def test_full_but_large_shm_is_a_warning(self):
        self.assertEqual(c.shared_memory(7900, 50).status, c.WARN)

    def test_host_shm_is_ok(self):
        self.assertEqual(c.shared_memory(7900, 7800).status, c.OK)


class CalibrationQualityTests(unittest.TestCase):
    def test_good_intrinsics(self):
        result = statuses(c.intrinsics_quality(intrinsics()))
        self.assertEqual(result["intrinseche: valori"], c.OK)
        self.assertEqual(result["intrinseche: errore di riproiezione"], c.OK)

    def test_bad_or_missing_intrinsics(self):
        self.assertEqual(statuses(c.intrinsics_quality(intrinsics(rms=1.4)))["intrinseche: errore di riproiezione"], c.FAIL)
        self.assertEqual(statuses(c.intrinsics_quality(intrinsics(rms=0.7)))["intrinseche: errore di riproiezione"], c.WARN)
        self.assertEqual(statuses(c.intrinsics_quality(intrinsics(cx=1500)))["intrinseche: valori"], c.FAIL)
        self.assertEqual(statuses(c.intrinsics_quality(intrinsics(fx=-1)))["intrinseche: valori"], c.FAIL)
        self.assertIn("intrinseche: viste", statuses(c.intrinsics_quality(intrinsics(views=6))))
        self.assertEqual(c.intrinsics_quality({"image_width": 1280})[0].status, c.FAIL)

    def test_good_handeye(self):
        result = statuses(c.handeye_quality(handeye()))
        self.assertTrue(all(v == c.OK for v in result.values()), result)

    def test_handeye_failures(self):
        self.assertEqual(statuses(c.handeye_quality(handeye(verified_on_new_poses=False)))["mano-occhio: verifica su pose nuove"], c.FAIL)
        self.assertEqual(statuses(c.handeye_quality(handeye(fit_passed=False)))["mano-occhio: fit"], c.FAIL)
        self.assertEqual(statuses(c.handeye_quality(handeye(flange_frame="lbr_link_0")))["mano-occhio: frame"], c.FAIL)
        skewed = handeye()
        skewed["T_base_color_optical"][0][0] = 2.0
        self.assertEqual(c.handeye_quality(skewed)[0].status, c.FAIL)
        self.assertEqual(c.handeye_quality({})[0].status, c.FAIL)

    def test_missing_files_are_a_fail_with_the_command_to_run(self):
        import argparse
        args = argparse.Namespace(intrinsics_yaml="/nonexistent/i.yaml", handeye_yaml="/nonexistent/h.yaml", config=None)
        result = c.check_calibration(args)
        self.assertTrue(all(k.status == c.FAIL for k in result))
        self.assertTrue(any("calibrate_camera.py" in k.fix for k in result))
        self.assertTrue(any("calibrate_hand_eye.py" in k.fix for k in result))


if __name__ == "__main__":
    unittest.main()
