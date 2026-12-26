import unittest

from runtime.config import (
    DriverConfig,
    GeometryConfig,
    RobotConfig,
    SpeedConfig,
    load_config,
    validate_config,
)


class TestConfigValidation(unittest.TestCase):
    def test_default_config_valid(self):
        cfg = RobotConfig()
        errors = validate_config(cfg)
        self.assertEqual(errors, [])

    def test_negative_speed_fails(self):
        cfg = RobotConfig(speed=SpeedConfig(max_linear=-1.0))
        errors = validate_config(cfg)
        self.assertTrue(any("max_linear" in e for e in errors))

    def test_zero_vehicle_width_fails(self):
        cfg = RobotConfig(geometry=GeometryConfig(vehicle_width=0))
        errors = validate_config(cfg)
        self.assertTrue(any("vehicle_width" in e for e in errors))

    def test_invalid_local_collision_envelope_fails(self):
        cfg = RobotConfig(
            geometry=GeometryConfig(
                collision_cylinder_radius=0.0,
                collision_cylinder_offset=-0.1,
                collision_clearance_below=-0.1,
            )
        )
        errors = validate_config(cfg)
        self.assertTrue(any("collision_cylinder_radius" in error for error in errors))
        self.assertTrue(any("collision_cylinder_offset" in error for error in errors))
        self.assertTrue(any("collision clearances" in error for error in errors))

    def test_support_height_calibration_must_be_bounded(self):
        for height, tolerance in ((-0.1, 0.0), (float("nan"), 0.0), (0.35, -0.1),
                                  (0.35, float("inf")), (0.0, 0.05), (0.35, 0.4)):
            with self.subTest(height=height, tolerance=tolerance):
                cfg = RobotConfig(geometry=GeometryConfig(
                    support_height=height, support_height_tolerance=tolerance,
                ))
                self.assertTrue(any("support_height" in e for e in validate_config(cfg)))

    def test_driver_control_rate_must_honor_lease_refresh(self):
        cfg = RobotConfig(driver=DriverConfig(control_rate=9.0))
        errors = validate_config(cfg)
        self.assertTrue(any("control_rate" in error for error in errors))

    def test_go2_requires_one_static_robot_subnet_binding(self):
        cfg = RobotConfig(
            driver=DriverConfig(
                backend="go2",
                network_interface="eth0",
            )
        )

        errors = validate_config(cfg)

        self.assertTrue(any("network_address" in error for error in errors))
        self.assertTrue(any("probe_ip" in error for error in errors))

    def test_go2_probe_must_share_the_configured_subnet(self):
        cfg = RobotConfig(
            driver=DriverConfig(
                backend="go2",
                network_interface="eth0",
                network_address="192.168.123.18/24",
                probe_ip="192.168.66.204",
            )
        )

        errors = validate_config(cfg)

        self.assertTrue(any("same subnet" in error for error in errors))

    def test_all_terrain_geometry_validation(self):
        # Shipped Go2 and Thunder V4 configs parse cleanly with all-terrain fields.
        for path in (
            "config/robots/unitree/go2/robot.yaml",
            "config/robots/doso/thunder_v4/robot.yaml",
        ):
            cfg = load_config(path, required=True)
            self.assertEqual(validate_config(cfg), [])
            self.assertIsNotNone(cfg.geometry.lower_body_half_width)
            self.assertIsNotNone(cfg.geometry.max_step_height)

        bad = RobotConfig(
            geometry=GeometryConfig(
                lower_body_half_width=0.0,
                max_climb_pitch_rad=41.2,
                min_tread_depth=-0.1,
            )
        )
        errors = validate_config(bad)
        self.assertTrue(any("lower_body_half_width" in error for error in errors))
        self.assertTrue(any("max_climb_pitch_rad" in error for error in errors))
        self.assertTrue(any("min_tread_depth" in error for error in errors))
