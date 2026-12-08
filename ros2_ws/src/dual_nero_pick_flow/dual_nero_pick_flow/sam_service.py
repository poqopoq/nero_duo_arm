#!/usr/bin/env python3
"""Standalone point-prompted SAM HTTP service for the pick-flow detector.

Supports both the original SAM image models and the faster SAM2 tiny image
models. Run this with an environment that provides torch/transformers. The ROS
node uses the system Python 3.10; this service is intentionally isolated from
ROS.
"""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import time
from typing import Optional

import cv2
import numpy as np
from PIL import Image
import torch
from transformers import (
    Sam2Model,
    Sam2Processor,
    SamModel,
    SamProcessor,
)


MAX_REQUEST_BYTES = 20 * 1024 * 1024


def resolve_backend(model_id: str, requested: str) -> str:
    backend = requested.strip().lower()
    if backend == 'auto':
        backend = 'sam2' if 'sam2' in model_id.lower() else 'sam'
    if backend not in {'sam', 'sam2'}:
        raise ValueError(f'unsupported SAM backend: {requested}')
    return backend


class SamRuntime:

    def __init__(
        self,
        model_id: str,
        device: str,
        torch_threads: int,
        backend: str = 'auto',
        mask_selection: str = 'auto',
    ) -> None:
        self.backend = resolve_backend(model_id, backend)
        self.model_id = model_id
        self.device = torch.device(device)
        selected = mask_selection.strip().lower()
        if selected == 'auto':
            selected = 'smallest' if self.backend == 'sam2' else 'score'
        if selected not in {'score', 'smallest'}:
            raise ValueError(f'unsupported mask selection: {mask_selection}')
        self.mask_selection = selected

        print(
            f'[sam] loading {self.backend} model {model_id} on {device} '
            f'(mask_selection={self.mask_selection})',
            flush=True,
        )
        torch.set_num_threads(max(1, int(torch_threads)))
        if self.backend == 'sam2':
            self.processor = Sam2Processor.from_pretrained(model_id)
            self.model = Sam2Model.from_pretrained(model_id)
        else:
            self.processor = SamProcessor.from_pretrained(model_id)
            self.model = SamModel.from_pretrained(model_id)
        self.model = self.model.to(self.device)
        self.model.eval()
        print('[sam] model ready', flush=True)

    def _select_mask(
        self,
        masks: torch.Tensor,
        scores: torch.Tensor,
    ) -> int:
        score_values = scores.detach().cpu().reshape(-1)
        if self.mask_selection == 'score':
            return int(torch.argmax(score_values).item())

        # SAM2 often returns part / object / whole-scene candidates for one
        # point. The highest IoU score can be the whole scene, so prefer the
        # smallest non-trivial candidate containing the prompt.
        mask_values = masks.reshape(-1, masks.shape[-2], masks.shape[-1])
        areas = mask_values.gt(0).flatten(1).sum(dim=1)
        image_area = int(masks.shape[-2] * masks.shape[-1])
        minimum_area = max(32, int(image_area * 0.001))
        valid = torch.nonzero(areas >= minimum_area, as_tuple=False).flatten()
        if valid.numel() == 0:
            return int(torch.argmax(score_values).item())
        valid_areas = areas[valid]
        return int(valid[int(torch.argmin(valid_areas).item())].item())

    def segment(
        self,
        image_bgr: np.ndarray,
        point: tuple[int, int],
    ) -> tuple[np.ndarray, float]:
        image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        image = Image.fromarray(image_rgb)
        if self.backend == 'sam2':
            input_points = [[[[int(point[0]), int(point[1])]]]]
        else:
            input_points = [[[int(point[0]), int(point[1])]]]

        inputs = self.processor(
            images=image,
            input_points=input_points,
            return_tensors='pt',
        )
        inputs = {
            key: value.to(self.device) if torch.is_tensor(value) else value
            for key, value in inputs.items()
        }
        with torch.inference_mode():
            outputs = self.model(**inputs, multimask_output=True)
            if self.backend == 'sam2':
                masks = self.processor.post_process_masks(
                    outputs.pred_masks.cpu(),
                    inputs['original_sizes'].cpu(),
                )[0]
            else:
                masks = self.processor.image_processor.post_process_masks(
                    outputs.pred_masks.cpu(),
                    inputs['original_sizes'].cpu(),
                    inputs['reshaped_input_sizes'].cpu(),
                )[0]
            scores = outputs.iou_scores.detach().cpu().reshape(-1)

        best = self._select_mask(masks, scores)
        mask_tensor = masks[best] if masks.ndim == 3 else masks[0, best]
        mask = (mask_tensor.numpy() > 0.0).astype(np.uint8) * 255
        if mask.shape != image_bgr.shape[:2]:
            raise RuntimeError(
                f'SAM returned mask shape {mask.shape}, expected '
                f'{image_bgr.shape[:2]}')
        return mask, float(scores[best].item())


class SamRequestHandler(BaseHTTPRequestHandler):

    runtime: Optional[SamRuntime] = None

    def log_message(self, format_string: str, *args) -> None:
        print(
            f'[sam] {self.address_string()} {format_string % args}',
            flush=True)

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path == '/health':
            runtime = self.runtime
            self._send_json(
                200,
                {
                    'ok': runtime is not None,
                    'model_loaded': runtime is not None,
                    'backend': None if runtime is None else runtime.backend,
                    'model_id': None if runtime is None else runtime.model_id,
                    'device': (
                        None if runtime is None else str(runtime.device)),
                    'mask_selection': (
                        None if runtime is None else runtime.mask_selection),
                },
            )
            return
        self._send_json(404, {'ok': False, 'error': 'not found'})

    def do_POST(self) -> None:  # noqa: N802
        if self.path != '/segment':
            self._send_json(404, {'ok': False, 'error': 'not found'})
            return
        if self.runtime is None:
            self._send_json(503, {'ok': False, 'error': 'SAM not ready'})
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0 or length > MAX_REQUEST_BYTES:
                raise ValueError('invalid request size')
            request = json.loads(self.rfile.read(length).decode('utf-8'))
            point = request.get('point', [0, 0])
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError('point must be [x, y]')
            prompt = (int(round(float(point[0]))), int(round(float(point[1]))))
            image_bytes = base64.b64decode(request['image_jpeg_base64'])
            encoded = np.frombuffer(image_bytes, dtype=np.uint8)
            image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('cannot decode image')
            if not (
                0 <= prompt[0] < image.shape[1]
                and 0 <= prompt[1] < image.shape[0]
            ):
                raise ValueError('prompt is outside the image')
            started = time.monotonic()
            mask, score = self.runtime.segment(image, prompt)
            elapsed_ms = (time.monotonic() - started) * 1000.0
            ok, mask_png = cv2.imencode('.png', mask)
            if not ok:
                raise RuntimeError('cannot encode mask')
            self._send_json(200, {
                'ok': True,
                'backend': self.runtime.backend,
                'model_id': self.runtime.model_id,
                'mask_png_base64': base64.b64encode(
                    mask_png.tobytes()).decode('ascii'),
                'iou_score': score,
                'inference_ms': elapsed_ms,
                'mask_width': int(mask.shape[1]),
                'mask_height': int(mask.shape[0]),
            })
        except Exception as exc:  # noqa: BLE001
            self._send_json(400, {'ok': False, 'error': str(exc)})


def main() -> None:
    parser = argparse.ArgumentParser(description='Point-prompted SAM JSON service')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument(
        '--backend', choices=['auto', 'sam', 'sam2'], default='auto',
        help='Model family; auto detects SAM2 from the model id')
    parser.add_argument(
        '--model-id', default='facebook/sam2.1-hiera-tiny')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument(
        '--mask-selection', choices=['auto', 'score', 'smallest'],
        default='auto',
        help='SAM2 defaults to smallest valid mask; SAM defaults to score')
    args = parser.parse_args()

    runtime = SamRuntime(
        args.model_id,
        args.device,
        args.threads,
        args.backend,
        args.mask_selection,
    )
    SamRequestHandler.runtime = runtime
    server = ThreadingHTTPServer((args.host, args.port), SamRequestHandler)
    print(f'[sam] listening on http://{args.host}:{args.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
