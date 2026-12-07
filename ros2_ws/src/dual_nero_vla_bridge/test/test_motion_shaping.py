from __future__ import annotations

import unittest

from dual_nero_vla_bridge.motion_shaping import (
    CommandTimingMonitor,
    JointReferenceShaper,
)


class JointReferenceShaperTest(unittest.TestCase):
    def _shaper(self, **kwargs):
        return JointReferenceShaper(
            velocity_limits=[0.5] * 2,
            acceleration_limits=[2.0] * 2,
            jerk_limits=[40.0] * 2,
            **kwargs,
        )

    def test_limits_and_convergence(self) -> None:
        shaper = self._shaper()
        shaper.reset([0.0, 0.0], now=0.0)
        shaper.set_target([0.4, -0.2], now=0.0, blend_sec=0.0)
        previous_velocity = [0.0, 0.0]
        max_velocity = [0.0, 0.0]
        max_acceleration = [0.0, 0.0]
        for index in range(1, 801):
            reference = shaper.step(index * 0.005)
            for joint in range(2):
                max_velocity[joint] = max(
                    max_velocity[joint], abs(reference.velocity[joint]))
                acceleration = abs(
                    reference.velocity[joint] - previous_velocity[joint]) / 0.005
                max_acceleration[joint] = max(
                    max_acceleration[joint], acceleration)
            previous_velocity = reference.velocity

        self.assertLessEqual(max(max_velocity), 0.5 + 1e-9)
        self.assertLessEqual(max(max_acceleration), 2.0 + 1e-6)
        self.assertAlmostEqual(reference.position[0], 0.4, places=4)
        self.assertAlmostEqual(reference.position[1], -0.2, places=4)

    def test_tracking_error_reduces_velocity_scale(self) -> None:
        shaper = self._shaper(
            tracking_error_slow_rad=0.05,
            tracking_error_high_rad=0.20,
            tracking_error_min_velocity_scale=0.2,
            tracking_error_filter_tau=0.0,
        )
        shaper.reset([0.0, 0.0], now=0.0)
        shaper.set_target([0.5, 0.5], now=0.0)
        reference = shaper.step(0.005, measured_position=[0.15, 0.0])
        self.assertLess(reference.velocity_scale, 1.0)
        self.assertGreaterEqual(reference.velocity_scale, 0.2)
        self.assertAlmostEqual(reference.tracking_error_rad, 0.15)

    def test_target_deadband_rejects_small_alternating_noise(self) -> None:
        shaper = JointReferenceShaper(
            velocity_limits=[1.0],
            acceleration_limits=[10.0],
            jerk_limits=None,
            target_deadband_rad=0.001,
        )
        shaper.reset([0.0], now=0.0)
        shaper.set_target([0.0005], now=0.0)
        first = shaper.step(0.005)
        self.assertAlmostEqual(first.target[0], 0.0005)
        shaper.set_target([0.0009], now=0.010)
        second = shaper.step(0.010)
        self.assertAlmostEqual(second.target[0], 0.0005)
        shaper.set_target([0.0016], now=0.015)
        third = shaper.step(0.015)
        self.assertAlmostEqual(third.target[0], 0.0016)

    def test_tracking_error_filter_reduces_scale_jitter(self) -> None:
        shaper = self._shaper(
            tracking_error_slow_rad=0.05,
            tracking_error_high_rad=0.20,
            tracking_error_min_velocity_scale=0.2,
            tracking_error_filter_tau=0.10,
        )
        shaper.reset([0.0, 0.0], now=0.0)
        shaper.set_target([0.5, 0.5], now=0.0)
        reference = shaper.step(0.005, measured_position=[0.15, 0.0])
        self.assertAlmostEqual(reference.tracking_error_rad, 0.15)
        self.assertLess(reference.filtered_tracking_error_rad, 0.15)
        self.assertGreater(reference.filtered_tracking_error_rad, 0.0)

    def test_command_timing_monitor_reports_gap_jitter(self) -> None:
        monitor = CommandTimingMonitor(window=10)
        for timestamp in (0.0, 0.010, 0.015, 0.025):
            snapshot = monitor.record(timestamp)
        self.assertEqual(snapshot['samples'], 4)
        self.assertAlmostEqual(snapshot['mean_gap_ms'], 8.333333, places=4)
        self.assertGreater(snapshot['jitter_ms'], 0.0)
        self.assertAlmostEqual(snapshot['max_gap_ms'], 10.0)
        self.assertEqual(monitor.snapshot(), snapshot)

    def test_new_target_blends_from_previous_target(self) -> None:
        shaper = JointReferenceShaper(
            velocity_limits=[10.0],
            acceleration_limits=[100.0],
            jerk_limits=None,
            position_gain=100.0,
        )
        shaper.reset([0.0], now=0.0)
        shaper.set_target([0.1], now=0.0)
        for index in range(1, 21):
            shaper.step(index * 0.005)
        shaper.set_target([0.2], now=0.1, blend_sec=0.05)
        early = shaper.step(0.101)
        self.assertLess(early.target[0], 0.2)
        middle = shaper.step(0.125)
        self.assertGreater(middle.target[0], early.target[0])
        late = shaper.step(0.150)
        self.assertAlmostEqual(late.target[0], 0.2, places=6)


if __name__ == '__main__':
    unittest.main()
