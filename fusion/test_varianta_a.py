# fusion/test_varianta_a.py
import unittest
import math
import time
from core import FusionCore


def feed_rtk_triangle_east(core: FusionCore, center_lat: float, center_lon: float) -> None:
    """Poda validni geometrii 3 RTK anten jako jednu synchronni epochu pro kurz 90 deg (Vychod)."""
    m_lat = 111139.0
    m_lon = 111139.0 * math.cos(math.radians(center_lat))
    # Pri kurzu 90 deg (Vychod): dopredu (+X_B) = Vychod (+lon), vlevo (+Y_B) = Sever (+lat)
    core.update_gnss_epoch({
        "gps": {"lat": center_lat, "lon": center_lon + 0.32 / m_lon, "hAcc": 0.02, "pos_type": "NARROW_INT", "trk_gnd": 90.0, "hor_spd": 1.0},
        "master": {"lat": center_lat + 0.24 / m_lat, "lon": center_lon + 0.25 / m_lon, "hAcc": 0.02, "pos_type": "NARROW_INT", "trk_gnd": 90.0, "hor_spd": 1.0},
        "slave": {"lat": center_lat - 0.24 / m_lat, "lon": center_lon + 0.25 / m_lon, "hAcc": 0.02, "pos_type": "NARROW_INT", "trk_gnd": 90.0, "hor_spd": 1.0},
    })


class TestFusionVariantaA(unittest.TestCase):
    def test_indoor_unanchored_local_odom_works_without_gps(self):
        core = FusionCore()
        self.assertFalse(core.ready)  # legacy SOLUTION ceka na GNSS

        t0 = time.monotonic()
        # Synchronni ODM 1.5 m/s (1575 mm/s pred kalibraci 1.05) + LIDAR_ODO v budove bez GNSS
        core.update_odometry(1575.0, 1575.0, left_steps=100, right_steps=100, ts=t0)
        core.update_imu(t0, delta_yaw=0.0, wz=0.0, pitch=1.5, roll=-0.5)

        for k in range(10):
            core.update_lidar_odo(
                dx=0.15, dy=0.01, dz=0.0, dyaw=0.0,
                dt_s=0.10, used_f9r_imu=True, ts_mono=t0 + (k + 1) * 0.02
            )

        lo = core.get_local_odom()
        mc = core.get_map_correction()
        self.assertTrue(lo["ready"])
        self.assertAlmostEqual(lo["x_m"], 1.50, delta=0.06)
        self.assertFalse(mc["anchored"])
        self.assertEqual(mc["source"], "UNANCHORED")

    def test_rtk_jump_absorbed_by_map_correction_without_breaking_local_odom(self):
        core = FusionCore()
        core.update_dual_heading(90.0, 0.5, "NARROW_INT", length=0.48)
        feed_rtk_triangle_east(core, 50.100000, 14.400000)
        self.assertTrue(core.global_localizer.anchored)

        t0 = time.monotonic()
        core.update_imu(t0, delta_yaw=0.0, wz=0.0, pitch=0.0, roll=0.0)
        core.update_lidar_odo(dx=2.0, dy=0.0, dz=0.0, dyaw=0.0, dt_s=0.20, used_f9r_imu=True, ts_mono=t0 + 0.05)
        odom_x_before = core.local_odom.x
        odom_y_before = core.local_odom.y

        # Simulace RTK skoku na vychod o +3.5 m oproti odom (+2.0 m pohyb +3.5 m skok = +5.5 m)
        dlon = 5.5 / (111139.0 * math.cos(math.radians(50.1)))
        feed_rtk_triangle_east(core, 50.100000, 14.400000 + dlon)

        # Hodinky #1 (`odom`) se nesmi ani hnout!
        self.assertAlmostEqual(core.local_odom.x, odom_x_before, places=6)
        self.assertAlmostEqual(core.local_odom.y, odom_y_before, places=6)
        # Hodinky #2 (`map <- odom`) pohltily cely ~3.5 m skok
        self.assertAlmostEqual(core.global_localizer.last_jump_m, 3.5, delta=0.25)
        self.assertAlmostEqual(core.global_localizer.tx_m, 3.5, delta=0.25)

    def test_wheel_lidar_mismatch_and_degeneracy_handling(self):
        core = FusionCore()
        t0 = time.monotonic()
        # Kola hlasi stani (0 mm/s), ale LIDAR-ODO hlasi tlaceni 0.4 m
        core.update_odometry(0.0, 0.0, left_steps=50, right_steps=50, ts=t0)
        core.update_odometry(0.0, 0.0, left_steps=50, right_steps=50, ts=t0 + 0.01)
        core.update_lidar_odo(
            dx=0.40, dy=0.0, dz=0.0, dyaw=0.0,
            dt_s=0.10, degenerate_trans=False, wheel_lidar_mismatch=True,
            ts_mono=time.monotonic()
        )
        self.assertAlmostEqual(core.local_odom.x, 0.40, delta=0.02)
        self.assertEqual(core.local_odom.source, "LIDAR_ODO")

        # Otevreny prostor (degenerate_trans=True): kola jedou 1.0 m/s, LIDAR-ODO hlasi 0 -> vyuzije ODM!
        core.update_odometry(1050.0, 1050.0, left_steps=60, right_steps=60, ts=time.monotonic())
        core.update_lidar_odo(
            dx=0.0, dy=0.20, dz=0.0, dyaw=0.0,
            dt_s=0.20, degenerate_trans=True, wheel_lidar_mismatch=False,
            ts_mono=time.monotonic()
        )
        # dx_odm = 1.0 m/s * 0.2 s = 0.20 m, y potlaceno faktorem 0.25 -> 0.05 m
        self.assertAlmostEqual(core.local_odom.x, 0.60, delta=0.05)
        self.assertAlmostEqual(core.local_odom.y, 0.05, delta=0.01)
        self.assertEqual(core.local_odom.source, "ODM_HYBRID")


if __name__ == "__main__":
    unittest.main()
