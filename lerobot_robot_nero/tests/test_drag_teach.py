from __future__ import annotations

import os
import socket
import tempfile
import threading
import unittest

from lerobot.teleoperators import TeleoperatorConfig, make_teleoperator_from_config
from lerobot.utils.import_utils import register_third_party_plugins

from lerobot_robot_nero import DragTeach, DragTeachConfig
from lerobot_robot_nero.bimanual import state_names
from lerobot_robot_nero.protocol import recv_frame, send_frame


class MockDragTeachBridge:
    def __init__(self, *, dry_run: bool = True, state_ready: bool = True) -> None:
        self.dry_run = dry_run
        self.state_ready = state_ready
        self._tmp = tempfile.TemporaryDirectory(prefix='nero-drag-teach-test-')
        self.socket_path = os.path.join(self._tmp.name, 'bridge.sock')
        self.state = [
            -0.1, -1.2, 0.3, 1.4, -0.2, 0.1, 1.5,
            -0.2, -1.1, 0.2, 1.3, -0.1, 0.2, 1.4,
            0.071, 0.090,
        ]
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.socket_path)
        self._server.listen(1)
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def __enter__(self) -> 'MockDragTeachBridge':
        self._thread.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self._server.close()
        self._thread.join(timeout=1.0)
        self._tmp.cleanup()

    def _serve(self) -> None:
        try:
            conn, _ = self._server.accept()
        except OSError:
            return
        with conn:
            while True:
                try:
                    request, _ = recv_frame(conn)
                except Exception:
                    break
                command = request.get('cmd')
                if command == 'ping':
                    send_frame(conn, {
                        'ok': True,
                        'bimanual': True,
                        'schema': 'joint16',
                        'dry_run': self.dry_run,
                        'state_ready': self.state_ready,
                    })
                elif command == 'get_observation':
                    send_frame(conn, {
                        'ok': True,
                        'schema': 'joint16',
                        'state': self.state,
                    })
                else:
                    send_frame(conn, {'ok': False, 'error': 'unsupported test command'})


class DragTeachPluginTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        register_third_party_plugins()

    def test_registration_and_action_features(self) -> None:
        self.assertIs(
            TeleoperatorConfig.get_choice_class('nero_drag_teach'),
            DragTeachConfig,
        )
        with MockDragTeachBridge() as bridge:
            teleop = make_teleoperator_from_config(
                DragTeachConfig(bridge_socket=bridge.socket_path))
            self.assertIsInstance(teleop, DragTeach)
            self.assertEqual(tuple(teleop.action_features), state_names('joint16'))
            self.assertEqual(len(teleop.action_features), 16)
            self.assertTrue(teleop.is_calibrated)

    def test_closed_loop_passthrough(self) -> None:
        with MockDragTeachBridge() as bridge:
            teleop = DragTeach(DragTeachConfig(bridge_socket=bridge.socket_path))
            teleop.connect()
            action = teleop.get_action()
            self.assertEqual(tuple(action), state_names('joint16'))
            self.assertAlmostEqual(action['right_nero_joint_1'], -0.1)
            self.assertAlmostEqual(action['left_nero_joint_7'], 1.4)
            self.assertAlmostEqual(action['right_gripper_width'], 0.071)
            self.assertAlmostEqual(action['left_gripper_width'], 0.090)
            teleop.disconnect()
            self.assertFalse(teleop.is_connected)

    def test_rejects_live_bridge(self) -> None:
        with MockDragTeachBridge(dry_run=False) as bridge:
            teleop = DragTeach(DragTeachConfig(bridge_socket=bridge.socket_path))
            with self.assertRaisesRegex(ConnectionError, 'execution_mode=dry_run'):
                teleop.connect()
            self.assertFalse(teleop.is_connected)

    def test_rejects_unready_state(self) -> None:
        with MockDragTeachBridge(state_ready=False) as bridge:
            teleop = DragTeach(DragTeachConfig(bridge_socket=bridge.socket_path))
            with self.assertRaisesRegex(ConnectionError, 'no fresh joint/gripper state'):
                teleop.connect()
            self.assertFalse(teleop.is_connected)


if __name__ == '__main__':
    unittest.main()
