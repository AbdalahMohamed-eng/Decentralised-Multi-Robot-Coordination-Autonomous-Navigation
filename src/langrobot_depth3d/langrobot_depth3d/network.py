"""The neural network: colour picture in, distance of every pixel [m] out. The only module that needs PyTorch."""
import hashlib
import os

import cv2
import numpy as np

MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)     # of the pictures it first learned from
PATCH = 14


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for part in iter(lambda: fh.read(1 << 20), b''):
            h.update(part)
    return h.hexdigest()


def prepare(rgb, size) -> np.ndarray:
    """h x w x 3 (0 to 255) -> 3 x height x width as the network wants it."""
    if size[0] % PATCH or size[1] % PATCH:
        raise ValueError(f'size {size}: multiples of {PATCH} only')
    small = cv2.resize(np.ascontiguousarray(rgb), tuple(size), interpolation=cv2.INTER_AREA).astype(np.float32) / 255
    return ((small - MEAN) / STD).transpose(2, 0, 1)


def load(model: str, weights: 'str | None' = None):
    """The network, from a local folder: nothing is downloaded."""
    import torch
    from transformers import AutoModelForDepthEstimation
    if not os.path.isdir(model):
        raise FileNotFoundError(f'{model}: the network is not there (docs/features/2d-to-3d.md)')
    m = AutoModelForDepthEstimation.from_pretrained(model, local_files_only=True)
    if weights:
        m.load_state_dict(torch.load(weights, weights_only=True, map_location='cpu'))
    return m.eval()


class DepthNetwork:
    def __init__(self, model: str, weights: 'str | None', size, threads: int = 0):
        import torch
        if threads:
            torch.set_num_threads(threads)
        self.torch, self.size, self.net = torch, tuple(size), load(model, weights)

    def __call__(self, rgb) -> np.ndarray:
        """Distance along the camera's axis [m], as large as the picture."""
        with self.torch.inference_mode():
            d = self.net(self.torch.from_numpy(prepare(rgb, self.size))[None]).predicted_depth[0].numpy()
        return cv2.resize(d, (rgb.shape[1], rgb.shape[0]))
