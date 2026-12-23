#!/usr/bin/env python3
import json
import os
import torch
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage as RosImage
from rcl_interfaces.msg import ParameterDescriptor
from cv_bridge import CvBridge

from ackermann_msgs.srv import DetectObject

import groundingdino
from groundingdino.util.inference import load_model, predict
from torchvision.ops import box_convert
import groundingdino.datasets.transforms as T
from PIL import Image as PILImage

DEVICE = "cuda" if torch.cuda.is_available() else "cpu"

# TF32 results in ~30% faster matmul on Ampere+ GPUs with negligible accuracy impact
if DEVICE == "cuda":
    torch.set_float32_matmul_precision("high")

GDINO_PKG_DIR = Path(groundingdino.__file__).parent

CONFIGS = {
    "tiny": {
        "config": str(GDINO_PKG_DIR / "config" / "GroundingDINO_SwinT_OGC.py"),
        "checkpoint": str(Path.home() / "GroundingDINO" / "weights" / "groundingdino_swint_ogc.pth")
    },
    "base": {
        "config": str(GDINO_PKG_DIR / "config" / "GroundingDINO_SwinB_cfg.py"),
        "checkpoint": str(Path.home() / "GroundingDINO" / "weights" / "groundingdino_swinb_cogcoor.pth")
    }
}

_TRANSFORM = T.Compose([
    T.RandomResize([800], max_size=1333),
    T.ToTensor(),
    T.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
])


class GroundingDinoNode(Node):

    def __init__(self):
        super().__init__("grounding_dino")

        self.declare_parameter("model_type",      "tiny",
            ParameterDescriptor(description="'tiny' or 'base'"))
        self.declare_parameter("box_threshold",   0.40,
            ParameterDescriptor(description="Min score to keep a detection"))
        self.declare_parameter("text_threshold",  0.30,
            ParameterDescriptor(description="Min score for label text match"))
        self.declare_parameter("checkpoint_path", "",
            ParameterDescriptor(description="Optional custom checkpoint (overrides default)"))

        self.box_thresh   = self.get_parameter("box_threshold").value
        self.text_thresh  = self.get_parameter("text_threshold").value
        model_type        = self.get_parameter("model_type").value
        custom_ckpt       = self.get_parameter("checkpoint_path").value

        if model_type not in CONFIGS:
            self.get_logger().warn(f"Unknown model_type '{model_type}'. Falling back to 'tiny'.")
            model_type = "tiny"

        config_path = CONFIGS[model_type]["config"]
        checkpoint  = custom_ckpt if custom_ckpt else CONFIGS[model_type]["checkpoint"]

        self.bridge = CvBridge()

        self.get_logger().info(f"Loading Grounding DINO '{model_type}' on {DEVICE.upper()} ...")
        self.model = load_model(config_path, checkpoint)
        self.model.to(DEVICE).eval()
        self.get_logger().info("Grounding DINO ready ✓")

        self.srv = self.create_service(DetectObject, 'detect_object', self._detect_callback)
        self.get_logger().info("Ready — listening for DetectObject service calls on ~/detect_object")


    def _detect_callback(self, request, response):
        self.get_logger().info(f"Detecting: '{request.prompt}'")
        try:
            result = self._detect(request.image, request.prompt)
            
            response.labels = result['labels']
            response.confidences = result['confidences']
            
            response.centers_x = [c[0] for c in result['centres_norm']]
            response.centers_y = [c[1] for c in result['centres_norm']]
            
            self.get_logger().info(f"  → {len(result['labels'])} detection(s): {result['labels']}")
        
        except Exception as e:
            self.get_logger().error(f"Detection failed: {e}")
            response.labels = []
            response.confidences = []
            response.centers_x = []
            response.centers_y = []

        return response

    def _detect(self, ros_img: RosImage, prompt: str) -> dict:
        cv_img = self.bridge.compressed_imgmsg_to_cv2(ros_img, desired_encoding="rgb8")
        pil_img = PILImage.fromarray(cv_img)
        image_np = np.array(pil_img)
        h, w = image_np.shape[:2]

        image_tensor, _ = _TRANSFORM(pil_img, None)

        with torch.no_grad():
            boxes, confidences, labels = predict(
                model=self.model,
                image=image_tensor,
                caption=prompt,
                box_threshold=self.box_thresh,
                text_threshold=self.text_thresh,
                device=DEVICE,
            )

        boxes_px   = boxes * torch.tensor([w, h, w, h], dtype=torch.float32)
        boxes_xyxy = box_convert(boxes_px, in_fmt="cxcywh", out_fmt="xyxy").numpy()

        return {
            "text_prompt":  prompt,
            "image_width":  w,
            "image_height": h,
            "labels":       labels,
            "confidences":  confidences.tolist(),
            "boxes_xyxy":   boxes_xyxy.tolist(),
            "centres_norm": [
                [(x1 + x2) / (2 * w), (y1 + y2) / (2 * h)]
                for x1, y1, x2, y2 in boxes_xyxy
            ],
        }


def main(args=None):
    rclpy.init(args=args)
    node = GroundingDinoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
