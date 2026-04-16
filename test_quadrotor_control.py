import unittest

from quadrotor_control import PayloadAwareController


class PayloadAwareControllerTests(unittest.TestCase):
    def test_hover_thrust_matches_estimated_mass(self):
        controller = PayloadAwareController(base_mass_kg=1.5)

        thrust = controller.update(
            desired_altitude_m=0.0,
            desired_velocity_mps=0.0,
            measured_altitude_m=0.0,
            measured_velocity_mps=0.0,
            measured_accel_mps2=0.0,
            dt_s=0.02,
        )

        self.assertAlmostEqual(thrust, 1.5 * 9.81, places=6)

    def test_mass_estimate_increases_when_payload_added(self):
        controller = PayloadAwareController(base_mass_kg=1.0, adaptation_rate=5.0)
        actual_mass = 1.6
        iterations = 120  # 120 control + 120 measurement updates at 50 Hz.

        for _ in range(iterations):
            thrust = controller.update(
                desired_altitude_m=0.0,
                desired_velocity_mps=0.0,
                measured_altitude_m=0.0,
                measured_velocity_mps=0.0,
                measured_accel_mps2=0.0,
                dt_s=0.02,
            )
            measured_accel = (thrust / actual_mass) - 9.81
            controller.update(
                desired_altitude_m=0.0,
                desired_velocity_mps=0.0,
                measured_altitude_m=0.0,
                measured_velocity_mps=0.0,
                measured_accel_mps2=measured_accel,
                dt_s=0.02,
            )

        self.assertGreater(controller.estimated_mass_kg, 1.3)
        self.assertLess(controller.estimated_mass_kg, 2.0)

    def test_requires_positive_timestep(self):
        controller = PayloadAwareController(base_mass_kg=1.0)
        with self.assertRaises(ValueError):
            controller.update(
                desired_altitude_m=0.0,
                desired_velocity_mps=0.0,
                measured_altitude_m=0.0,
                measured_velocity_mps=0.0,
                measured_accel_mps2=0.0,
                dt_s=0.0,
            )


if __name__ == "__main__":
    unittest.main()
