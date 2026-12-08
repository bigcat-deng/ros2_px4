#!/usr/bin/env python3
"""Generate 1 m ground QR sticker textures + Gazebo models for venue_25.

Payloads are plaintext target_01 … target_06 (not ArUco). Writes:
  materials/ground_qr/target_XX.png
  gz_models/ground_qr_target_XX/{model.config,model.sdf,target_XX.png}

No ring/pad — sticker model is QR-only. Re-run before syncing to PX4 gz/models.
"""
from __future__ import annotations

from pathlib import Path

import qrcode
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
MATERIALS = ROOT / "materials" / "ground_qr"
MODELS = ROOT / "gz_models"
# 1024² keeps crisp modules while staying lighter than 2048 for Gazebo GPU upload.
PX = 1024


def build_one(i: int) -> Path:
    payload = f"target_{i:02d}"
    qr = qrcode.QRCode(
        version=None,
        error_correction=qrcode.constants.ERROR_CORRECT_M,
        box_size=40,
        border=4,
    )
    qr.add_data(payload)
    qr.make(fit=True)
    img = qr.make_image(fill_color="black", back_color="white").convert("RGB")
    img = img.resize((PX, PX), Image.NEAREST)

    MATERIALS.mkdir(parents=True, exist_ok=True)
    mat = MATERIALS / f"{payload}.png"
    img.save(mat, format="PNG")

    model_dir = MODELS / f"ground_qr_{payload}"
    model_dir.mkdir(parents=True, exist_ok=True)
    tex = model_dir / f"{payload}.png"
    img.save(tex, format="PNG")

    (model_dir / "model.config").write_text(
        f"""<?xml version="1.0"?>
<model>
  <name>ground_qr_{payload}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>venue_25</name>
  </author>
  <description>1 m ground QR sticker encoding plaintext {payload} (QR only, no ring/pad)</description>
</model>
"""
    )
    # Pose z is applied by the world <include>; keep model-local pose at origin.
    # metalness=0 / roughness=1 → crisp B/W albedo (not shiny metal noise).
    (model_dir / "model.sdf").write_text(
        f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="ground_qr_{payload}">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="link">
      <visual name="qr_sticker">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>1.0 1.0</size>
          </plane>
        </geometry>
        <material>
          <diffuse>1 1 1 1</diffuse>
          <ambient>1 1 1 1</ambient>
          <specular>0 0 0 1</specular>
          <pbr>
            <metal>
              <albedo_map>model://ground_qr_{payload}/{payload}.png</albedo_map>
              <metalness>0.0</metalness>
              <roughness>1.0</roughness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    )
    return tex


def main() -> None:
    for i in range(1, 7):
        path = build_one(i)
        print(f"wrote {path}")


if __name__ == "__main__":
    main()
