#!/usr/bin/env python3
"""Render a control-plane deployment config into server/client runtime files."""
from __future__ import annotations

import argparse
import json
import shlex
import sys
from pathlib import Path
from typing import Any

import yaml

INTERFACES = {
    'joint': {
        'action_schema': 'joint16',
        'policy_robot_type': 'nero_dual_joint16',
        'semantics': 'nero-bimanual-joint16-rad-metres-v1',
        'scene_image_width': 224,
        'scene_image_height': 224,
        'left_wrist_image_width': 224,
        'left_wrist_image_height': 224,
        'right_wrist_image_width': 224,
        'right_wrist_image_height': 224,
        'scene_camera_key': 'base_0_rgb',
        'left_wrist_camera_key': 'left_wrist_0_rgb',
        'right_wrist_camera_key': 'right_wrist_0_rgb',
        'home_position_file': 'deployment/config/joint16_home.yaml',
        'rename_map': {},
    },
    'ee': {
        'action_schema': 'rot6d20',
        'policy_robot_type': 'xtac_umi_g1',
        'semantics': 'nero-bimanual-tcp-metres-rot6d-gripper-normalized-v1',
        'scene_image_width': 640,
        'scene_image_height': 480,
        'left_wrist_image_width': 640,
        'left_wrist_image_height': 480,
        'right_wrist_image_width': 640,
        'right_wrist_image_height': 480,
        'scene_camera_key': 'side',
        'left_wrist_camera_key': 'left_wrist',
        'right_wrist_camera_key': 'right_wrist',
        'home_position_file': '',
        'rename_map': {
            'observation.images.side': 'observation.images.camera1',
            'observation.images.left_wrist': 'observation.images.camera2',
            'observation.images.right_wrist': 'observation.images.camera3',
        },
    },
}


def _require(mapping: dict[str, Any], key: str, section: str) -> Any:
    value = mapping.get(key)
    if value is None or value == '':
        raise ValueError(f'{section}.{key} is required')
    return value


def _as_float(value: Any, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be numeric') from exc
    if result <= 0:
        raise ValueError(f'{name} must be positive')
    return result


def _as_int(value: Any, name: str) -> int:
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be an integer') from exc
    return result


def load_control_config(path: Path) -> dict[str, Any]:
    try:
        document = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'cannot read {path}: {exc}') from exc
    if not isinstance(document, dict):
        raise ValueError(f'{path} must contain a YAML mapping')

    interface = str(document.get('interface', 'joint')).strip().lower()
    if interface not in INTERFACES:
        raise ValueError(f'interface must be joint or ee, got {interface!r}')

    server = document.get('server') or {}
    model = document.get('model') or {}
    control = document.get('control') or {}
    gripper = document.get('gripper') or {}
    webapp = document.get('webapp') or {}
    if not isinstance(server, dict) or not isinstance(model, dict) or not isinstance(control, dict):
        raise ValueError('server/model/control sections must be mappings')
    if not isinstance(gripper, dict) or not isinstance(webapp, dict):
        raise ValueError('gripper/webapp sections must be mappings')

    speed = _as_int(control.get('driver_speed_percent', 40), 'control.driver_speed_percent')
    if not 1 <= speed <= 100:
        raise ValueError('control.driver_speed_percent must be in 1..100')
    port = _as_int(server.get('port', 7447), 'server.port')
    if not 1 <= port <= 65535:
        raise ValueError('server.port must be in 1..65535')
    fps = _as_float(model.get('fps', 30.0), 'model.fps')
    inference_mode = str(model.get('inference_mode', 'chunk')).strip().lower()
    if inference_mode not in {'rtc_trained', 'rtc_guided', 'chunk'}:
        raise ValueError('model.inference_mode must be rtc_trained, rtc_guided or chunk')

    result = dict(document)
    result['interface'] = interface
    result['server'] = {
        **server,
        'host': str(_require(server, 'host', 'server')),
        'user': str(_require(server, 'user', 'server')),
        'repo': str(_require(server, 'repo', 'server')),
        'control_socket': str(server.get('control_socket', '/tmp/nero_deploy_ssh')),
        'port': port,
    }
    result['model'] = {
        **model,
        'checkpoint': str(_require(model, 'checkpoint', 'model')),
        'deployment': str(_require(model, 'deployment', 'model')),
        'device': str(model.get('device', 'cuda:0')),
        'server_template': str(_require(model, 'server_template', 'model')),
        'inference_mode': inference_mode,
        'fps': fps,
        'task': str(_require(model, 'task', 'model')),
    }
    result['control'] = {**control, 'driver_speed_percent': speed}
    result['gripper'] = {
        'backend': str(gripper.get('backend', 'canfd')).strip().lower(),
        'left_present': bool(gripper.get('left_present', False)),
        'right_present': bool(gripper.get('right_present', True)),
        'left_can_interface': str(gripper.get('left_can_interface', 'can0')),
        'right_can_interface': str(gripper.get('right_can_interface', 'can1')),
        'max_m': _as_float(gripper.get('max_m', 0.12), 'gripper.max_m'),
        'feedback_timeout_sec': _as_float(
            gripper.get('feedback_timeout_sec', 1.5),
            'gripper.feedback_timeout_sec'),
        'tactile_enabled': bool(gripper.get('tactile_enabled', False)),
        'tactile_rate': _as_float(gripper.get('tactile_rate', 1000.0), 'gripper.tactile_rate'),
        'left_hold_width_m': _as_float(gripper.get('left_hold_width_m', 0.09), 'gripper.left_hold_width_m'),
    }
    result['webapp'] = {
        'http_host': str(webapp.get('http_host', '0.0.0.0')),
        'http_port': _as_int(webapp.get('http_port', 8080), 'webapp.http_port'),
    }
    return result


def build_server_config(root: Path, cfg: dict[str, Any]) -> dict[str, Any]:
    model = cfg['model']
    template = root / model['server_template']
    try:
        server_cfg = yaml.safe_load(template.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'cannot read server template {template}: {exc}') from exc
    if not isinstance(server_cfg, dict):
        raise ValueError(f'{template} must contain a YAML mapping')
    server_cfg.setdefault('model', {})
    server_cfg.setdefault('execution', {})
    server_cfg['deployment'] = model['deployment']
    server_cfg['model']['repo_or_path'] = model['checkpoint']
    server_cfg['model']['device'] = model['device']
    server_cfg['execution']['action_fps'] = model['fps']
    mode = model['inference_mode']
    if mode == 'chunk':
        server_cfg['execution']['supported_modes'] = ['chunk']
    else:
        server_cfg['execution']['supported_modes'] = [mode]
        rtc = server_cfg['execution'].setdefault('rtc', {})
        rtc['enabled'] = True
        rtc['mode'] = 'trained' if mode == 'rtc_trained' else 'guided'
    return server_cfg


def build_runtime(root: Path, cfg: dict[str, Any], output_dir: Path) -> dict[str, Any]:
    interface = cfg['interface']
    model = cfg['model']
    control = cfg['control']
    gripper = cfg['gripper']
    webapp = cfg['webapp']
    defaults = INTERFACES[interface]
    runtime = {
        'interface': interface,
        **defaults,
        'deployment': model['deployment'],
        'inference_mode': model['inference_mode'],
        'task': model['task'],
        'fps': model['fps'],
        'refill_seconds': _as_float(control.get('refill_seconds', 0.8), 'control.refill_seconds'),
        'reset_duration_s': _as_float(control.get('reset_duration_s', 8.0), 'control.reset_duration_s'),
        'reset_settle_timeout_s': _as_float(
            control.get('reset_settle_timeout_s', 60.0), 'control.reset_settle_timeout_s'),
        'home_position_file': (
            str(root / defaults['home_position_file'])
            if defaults['home_position_file'] else ''
        ),
        'server_config_local': str(output_dir / 'server.yaml'),
        'server_config_remote': str(
            Path(cfg['server']['repo']) / 'deployment/config/runtime_server.yaml'),
        'webapp': webapp,
        'server': cfg['server'],
        'gripper': gripper,
        'control': control,
    }
    return runtime


def render(root: Path, config_path: Path, output_dir: Path) -> tuple[Path, Path, Path]:
    cfg = load_control_config(config_path)
    output_dir.mkdir(parents=True, exist_ok=True)
    server_cfg = build_server_config(root, cfg)
    runtime = build_runtime(root, cfg, output_dir)
    server_path = output_dir / 'server.yaml'
    runtime_path = output_dir / 'deploy.json'
    env_path = output_dir / 'deploy.env'
    server_path.write_text(
        yaml.safe_dump(server_cfg, sort_keys=False, allow_unicode=True),
        encoding='utf-8',
    )
    runtime_path.write_text(
        json.dumps(runtime, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )
    control = runtime['control']
    gripper = runtime['gripper']
    webapp = runtime['webapp']
    exports = {
        'NERO_RUNTIME_CONFIG': str(runtime_path),
        'NERO_DEPLOYMENT': str(runtime['deployment']),
        'NERO_INFERENCE_MODE': str(runtime['inference_mode']),
        'NERO_RUNTIME_SERVER_CONFIG': str(server_path),
        'NERO_INFERENCE_SCRIPT': str(root / 'deployment/scripts/nero_run_rollout.sh'),
        'NERO_TASK': str(runtime['task']),
        'NERO_ACTION_SCHEMA': str(runtime['action_schema']),
        'NERO_INTERFACE': str(runtime['interface']),
        'JOINT16_SERVER_CONFIG': str(server_path),
        'JOINT16_INFERENCE_MODE': str(runtime['inference_mode']),
        'JOINT16_ACTION_SCHEMA': str(runtime['action_schema']),
        'JOINT16_SCENE_CAMERA_KEY': str(runtime['scene_camera_key']),
        'JOINT16_LEFT_WRIST_CAMERA_KEY': str(runtime['left_wrist_camera_key']),
        'JOINT16_RIGHT_WRIST_CAMERA_KEY': str(runtime['right_wrist_camera_key']),
        'JOINT16_SERVER_REPO': str(runtime['server']['repo']),
        'JOINT16_SERVER_HOST': str(runtime['server']['host']),
        'JOINT16_SERVER_USER': str(runtime['server']['user']),
        'JOINT16_SERVER_PORT': str(runtime['server']['port']),
        'NERO_SSH_CONTROL_PATH': str(runtime['server']['control_socket']),
        'NERO_CONTROL_SOCKET': str(runtime['server']['control_socket']),
        'JOINT16_START_WEBAPP': 'true',
        'JOINT16_KEEP_SERVER_TUNNEL': 'true',
        'JOINT16_DRIVER_SPEED_PERCENT': str(control.get('driver_speed_percent', 40)),
        'JOINT16_JOINT_VELOCITY_LIMITS': str(control.get('joint_velocity_limits', '0.6,0.6,0.6,0.6,0.6,0.6,0.6')),
        'JOINT16_JOINT_ACCELERATION_LIMITS': str(control.get('joint_acceleration_limits', '1.0,1.0,1.0,1.0,1.0,1.0,1.0')),
        'JOINT16_REFERENCE_VELOCITY_LIMITS': str(control.get('reference_velocity_limits', '0.6,0.6,0.6,0.6,0.6,0.6,0.6')),
        'JOINT16_REFERENCE_ACCELERATION_LIMITS': str(control.get('reference_acceleration_limits', '1.0,1.0,1.0,1.0,1.0,1.0,1.0')),
        'JOINT16_REFERENCE_JERK_LIMITS': str(control.get('reference_jerk_limits', '40,40,40,40,40,40,40')),
        'JOINT16_MAX_JOINT_STEP_RAD': str(control.get('max_joint_step_rad', 0.02)),
        'JOINT16_REFERENCE_DEADBAND_RAD': str(control.get('reference_deadband_rad', 0.001)),
        'JOINT16_TRACKING_ERROR_FILTER_TAU_SEC': str(control.get('tracking_error_filter_tau_sec', 0.10)),
        'JOINT16_REFILL_SEC': str(runtime['refill_seconds']),
        'JOINT16_RESET_DURATION_SEC': str(runtime['reset_duration_s']),
        'JOINT16_RESET_SETTLE_TIMEOUT_SEC': str(runtime['reset_settle_timeout_s']),
        'JOINT16_GRIPPER_MOTION': 'true',
        'JOINT16_GRIPPER_BACKEND': str(gripper['backend']),
        'JOINT16_LEFT_GRIPPER_PRESENT': str(gripper['left_present']).lower(),
        'JOINT16_RIGHT_GRIPPER_PRESENT': str(gripper['right_present']).lower(),
        'JOINT16_LEFT_GRIPPER_CAN_INTERFACE': str(gripper['left_can_interface']),
        'JOINT16_RIGHT_GRIPPER_CAN_INTERFACE': str(gripper['right_can_interface']),
        'JOINT16_GRIPPER_MAX_M': str(gripper['max_m']),
        'JOINT16_GRIPPER_FEEDBACK_TIMEOUT_SEC': str(gripper['feedback_timeout_sec']),
        'JOINT16_GRIPPER_TACTILE_ENABLED': str(gripper['tactile_enabled']).lower(),
        'JOINT16_GRIPPER_TACTILE_RATE': str(gripper['tactile_rate']),
        'JOINT16_LEFT_GRIPPER_HOLD_WIDTH_M': str(gripper['left_hold_width_m']),
        'NERO_WEBAPP_HOST': str(webapp['http_host']),
        'NERO_WEBAPP_PORT': str(webapp['http_port']),
        'JOINT16_WEBAPP_HOST': str(webapp['http_host']),
        'JOINT16_WEBAPP_PORT': str(webapp['http_port']),
    }
    env_path.write_text(
        '\n'.join(f'export {key}={shlex.quote(value)}' for key, value in exports.items()) + '\n',
        encoding='utf-8',
    )
    return server_path, runtime_path, env_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--config', type=Path,
        default=Path('/home/work/nero_duo_arm/deployment/config/robot_deploy.yaml'))
    parser.add_argument(
        '--output-dir', type=Path,
        default=Path('/home/work/nero_duo_arm/deployment/config/runtime'))
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    root = Path('/home/work/nero_duo_arm')
    try:
        cfg = load_control_config(args.config)
        build_server_config(root, cfg)
        build_runtime(root, cfg, args.output_dir)
        if args.check:
            print(
                f"CHECK OK interface={cfg['interface']} "
                f"deployment={cfg['model']['deployment']} "
                f"mode={cfg['model']['inference_mode']} "
                f"speed={cfg['control']['driver_speed_percent']}%")
            return 0
        server_path, runtime_path, env_path = render(root, args.config, args.output_dir)
    except ValueError as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    print(f'server config: {server_path}')
    print(f'client runtime: {runtime_path}')
    print(f'webapp env: {env_path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
