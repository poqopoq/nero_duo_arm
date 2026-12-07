#!/usr/bin/env python3
"""Interactive, read-only calibration of fingertip force axes and signs."""
from __future__ import annotations

from datetime import datetime
import json
import math
from pathlib import Path
import sys
import threading
import time

from dual_nero_gripper_ft_sensor_msgs.msg import SixAxisForce
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from .fingertip_calibration_core import (
    axis_stats,
    mean_vector,
    normal_vector_from_press,
    select_normal_axis,
    select_tangent_axes,
)


class FingertipCalibrationNode(Node):

    def __init__(self) -> None:
        super().__init__('calibrate_fingertips')
        self.declare_parameter('side', 'right')
        self.declare_parameter('baseline_seconds', 10.0)
        self.declare_parameter('capture_seconds', 5.0)
        self.declare_parameter(
            'output_dir',
            '/home/work/nero_duo_arm/deployment/calibration_results')
        self.declare_parameter('minimum_normal_response', 0.05)
        self.declare_parameter('minimum_tangent_response', 0.02)

        self._side = str(self.get_parameter('side').value).strip().lower()
        if self._side not in {'left', 'right'}:
            raise ValueError("side must be 'left' or 'right'")
        self._baseline_seconds = float(
            self.get_parameter('baseline_seconds').value)
        self._capture_seconds = float(
            self.get_parameter('capture_seconds').value)
        self._output_dir = Path(
            str(self.get_parameter('output_dir').value)).expanduser()
        self._minimum_normal_response = float(
            self.get_parameter('minimum_normal_response').value)
        self._minimum_tangent_response = float(
            self.get_parameter('minimum_tangent_response').value)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        prefix = f'/{self._side}_gripper/tactile'
        self._latest_a: tuple[float, ...] | None = None
        self._latest_b: tuple[float, ...] | None = None
        self._latest_a_time = 0.0
        self._latest_b_time = 0.0
        self.create_subscription(
            SixAxisForce, f'{prefix}/a', self._on_a, qos)
        self.create_subscription(
            SixAxisForce, f'{prefix}/b', self._on_b, qos)

        self._stop = threading.Event()
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._spin_thread = threading.Thread(
            target=self._spin, name='fingertip-calibration-spin', daemon=True)

    def start(self) -> None:
        self._spin_thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._executor.shutdown()
        if self._spin_thread.is_alive():
            self._spin_thread.join(timeout=1.0)

    def _spin(self) -> None:
        try:
            while not self._stop.is_set():
                self._executor.spin_once(timeout_sec=0.05)
        except Exception:
            pass

    def _on_a(self, message: SixAxisForce) -> None:
        self._latest_a = tuple(float(value) for value in message.data)
        self._latest_a_time = time.monotonic()

    def _on_b(self, message: SixAxisForce) -> None:
        self._latest_b = tuple(float(value) for value in message.data)
        self._latest_b_time = time.monotonic()

    def wait_for_data(self, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.sample_pair() is not None:
                return True
            time.sleep(0.05)
        return False

    def sample_pair(self):
        now = time.monotonic()
        if self._latest_a is None or self._latest_b is None:
            return None
        if now - self._latest_a_time > 0.2:
            return None
        if now - self._latest_b_time > 0.2:
            return None
        return self._latest_a, self._latest_b

    def capture(self, seconds: float):
        samples_a = []
        samples_b = []
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pair = self.sample_pair()
            if pair is not None:
                samples_a.append(pair[0])
                samples_b.append(pair[1])
            time.sleep(0.01)
        if not samples_a or not samples_b:
            raise RuntimeError('no fresh tactile samples during capture')
        return samples_a, samples_b


def _countdown(seconds: int = 3) -> None:
    for remaining in range(seconds, 0, -1):
        print(f'  {remaining}...', flush=True)
        time.sleep(1.0)


def _capture_phase(node, title: str, seconds: float):
    print(f'\n[{title}]')
    input('准备好后按 Enter，随后有 3 秒倒计时: ')
    _countdown(3)
    print(f'  采集中 {seconds:.1f}s，请保持动作...', flush=True)
    return node.capture(seconds)


def _print_stats(label: str, stats) -> None:
    print(f'\n{label} mean: '
          + ' '.join(f'{value:9.4f}' for value in stats.mean), flush=True)
    print(f'{label} std : '
          + ' '.join(f'{value:9.4f}' for value in stats.std), flush=True)
    print(f'{label} span: '
          + ' '.join(f'{value:9.4f}' for value in stats.span), flush=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FingertipCalibrationNode()
        node.start()
        print('指尖轴/符号标定（只读，不会控制夹爪）')
        print('要求：夹爪张开，标定 A 面时不要碰 B 面；标定 B 面时不要碰 A 面。')
        if not node.wait_for_data():
            raise RuntimeError(
                '没有收到两路触觉数据；检查 /<side>_gripper/tactile/{a,b}')
        print(f'数据已就绪，空载采集 {node._baseline_seconds:.1f}s...')
        baseline_a, baseline_b = node.capture(node._baseline_seconds)
        baseline_stats_a = axis_stats(baseline_a)
        baseline_stats_b = axis_stats(baseline_b)
        _print_stats('A baseline', baseline_stats_a)
        _print_stats('B baseline', baseline_stats_b)
        baseline_mean_a = baseline_stats_a.mean
        baseline_mean_b = baseline_stats_b.mean

        presses = {}
        for face in ('a', 'b'):
            upper = face.upper()
            normal_a, normal_b = _capture_phase(
                node,
                f'{upper} 法向按压：垂直压入指尖表面',
                node._capture_seconds,
            )
            tangent1_a, tangent1_b = _capture_phase(
                node,
                f'{upper} 切向方向1：保持法向预压，沿切向拖动',
                node._capture_seconds,
            )
            tangent2_a, tangent2_b = _capture_phase(
                node,
                f'{upper} 切向方向2：保持法向预压，沿正交切向拖动',
                node._capture_seconds,
            )
            if face == 'a':
                presses['a'] = {
                    'normal': mean_vector(normal_a),
                    'tangent1': mean_vector(tangent1_a),
                    'tangent2': mean_vector(tangent2_a),
                }
            else:
                presses['b'] = {
                    'normal': mean_vector(normal_b),
                    'tangent1': mean_vector(tangent1_b),
                    'tangent2': mean_vector(tangent2_b),
                }

        normal_a = select_normal_axis(
            baseline_mean_a,
            presses['a']['normal'],
            node._minimum_normal_response,
        )
        normal_b = select_normal_axis(
            baseline_mean_b,
            presses['b']['normal'],
            node._minimum_normal_response,
        )
        normal_vector_a = normal_vector_from_press(
            baseline_mean_a, presses['a']['normal'])
        normal_vector_b = normal_vector_from_press(
            baseline_mean_b, presses['b']['normal'])
        tangent_a = select_tangent_axes(
            presses['a']['normal'],
            presses['a']['tangent1'],
            presses['a']['tangent2'],
            normal_a.axis,
            node._minimum_tangent_response,
        )
        tangent_b = select_tangent_axes(
            presses['b']['normal'],
            presses['b']['tangent1'],
            presses['b']['tangent2'],
            normal_b.axis,
            node._minimum_tangent_response,
        )

        result = {
            'generated_at': datetime.now().isoformat(timespec='seconds'),
            'side': node._side,
            'normal_vector_a': normal_vector_a,
            'normal_axis_a': normal_a.axis,
            'normal_sign_a': normal_a.sign,
            'tangent_axis_a1': tangent_a.axes[0],
            'tangent_axis_a2': tangent_a.axes[1],
            'normal_vector_b': normal_vector_b,
            'normal_axis_b': normal_b.axis,
            'normal_sign_b': normal_b.sign,
            'tangent_axis_b1': tangent_b.axes[0],
            'tangent_axis_b2': tangent_b.axes[1],
            'normal_confidence_a': normal_a.confidence,
            'normal_confidence_b': normal_b.confidence,
            'tangent_confidence_a': tangent_a.confidence,
            'tangent_confidence_b': tangent_b.confidence,
            'baseline': {
                'a': {
                    'mean': baseline_stats_a.mean,
                    'std': baseline_stats_a.std,
                    'span': baseline_stats_a.span,
                },
                'b': {
                    'mean': baseline_stats_b.mean,
                    'std': baseline_stats_b.std,
                    'span': baseline_stats_b.span,
                },
            },
            'press_means': presses,
        }
        node._output_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        output = node._output_dir / (
            f'fingertip_axis_map_{node._side}_{stamp}.json')
        output.write_text(
            json.dumps(result, indent=2, ensure_ascii=False) + '\n',
            encoding='utf-8')

        print('\n=== 标定结果 ===')
        print('normal_vector_a:',
              [round(value, 9) for value in normal_vector_a])
        print(f'normal_axis_a: {normal_a.axis}')
        print(f'normal_sign_a: {normal_a.sign:.1f}')
        print(f'tangent_axis_a1: {tangent_a.axes[0]}')
        print(f'tangent_axis_a2: {tangent_a.axes[1]}')
        print('normal_vector_b:',
              [round(value, 9) for value in normal_vector_b])
        print(f'normal_axis_b: {normal_b.axis}')
        print(f'normal_sign_b: {normal_b.sign:.1f}')
        print(f'tangent_axis_b1: {tangent_b.axes[0]}')
        print(f'tangent_axis_b2: {tangent_b.axes[1]}')
        print('\nA responses normal:', normal_a.responses)
        print('A responses tangent:', tangent_a.responses)
        print('B responses normal:', normal_b.responses)
        print('B responses tangent:', tangent_b.responses)
        print(f'\n结果文件: {output}')
        if min(
            normal_a.confidence,
            normal_b.confidence,
            tangent_a.confidence,
            tangent_b.confidence,
        ) < 1.5:
            print('\nWARNING: 至少一个方向响应区分度不足，建议重新标定。')
    except (KeyboardInterrupt, EOFError):
        print('\nCALIBRATION CANCELLED', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:  # noqa: BLE001
        print(f'CALIBRATION FAILED: {exc}', file=sys.stderr)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
