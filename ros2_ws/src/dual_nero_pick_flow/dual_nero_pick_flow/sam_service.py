#!/usr/bin/env python3
"""Standalone point-prompted SAM HTTP service for the pick-flow detector.

Run this with an environment that provides torch/transformers. The ROS node
uses the system Python 3.10; this service is intentionally isolated from ROS.
"""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import time
from typing import Optional

import cv2
import numpy as np
from PIL import Image
import torch
from transformers import SamModel, SamProcessor


MAX_REQUEST_BYTES = 20 * 1024 * 1024


class SamRuntime:

    def __init__(
        self,
        model_id: str,
        device: str,
        torch_threads: int,
    ) -> None:
        print(f'[sam] loading model {model_id} on {device}', flush=True)
        torch.set_num_threads(max(1, int(torch_threads)))
        self.device = torch.device(device)
        self.processor = SamProcessor.from_pretrained(model_id)
        self.model = SamModel.from_pretrained(model_id).to(self.device)
        self.model.eval()
        print('[sam] model ready', flush=True)

    def segment(
        self,
        image_bgr: np.ndarray,
        point: tuple[int, int],
    ) -> tuple[np.ndarray, float]:
        image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        image = Image.fromarray(image_rgb)
        inputs = self.processor(
            images=image,
            input_points=[[[int(point[0]), int(point[1])]]],
            return_tensors='pt',
        )
        inputs = {
            key: value.to(self.device) if torch.is_tensor(value) else value
            for key, value in inputs.items()
        }
        with torch.inference_mode():
            outputs = self.model(**inputs)
            masks = self.processor.image_processor.post_process_masks(
                outputs.pred_masks.cpu(),
                inputs['original_sizes'].cpu(),
                inputs['reshaped_input_sizes'].cpu(),
            )[0]
            scores = outputs.iou_scores.detach().cpu().reshape(-1)
        best = int(torch.argmax(scores).item())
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
            self._send_json(
                200,
                {'ok': self.runtime is not None,
                 'model_loaded': self.runtime is not None},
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
    parser.add_argument('--model-id', default='facebook/sam-vit-base')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()

    runtime = SamRuntime(args.model_id, args.device, args.threads)
    SamRequestHandler.runtime = runtime
    server = ThreadingHTTPServer((args.host, args.port), SamRequestHandler)
    print(f'[sam] listening on http://{args.host}:{args.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
