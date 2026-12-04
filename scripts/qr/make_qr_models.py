#!/usr/bin/env python3
"""Make the QR-code plates for Gazebo (M5.9 N, decision D-016).

In this phase the gas-shutoff button is represented by a QR code on the wall: the robot finds
the code with its camera and reads the text. Only the plate whose text is TARGET_TEXT is the
goal; plates with other texts are decoys (other equipment on the walls).

For every entry of PLATES this script writes a Gazebo model folder
  src/gas_robot_bringup/models/<name>/
      model.config, model.sdf
      materials/scripts/<name>.material, materials/textures/<name>.png
The plate is a thin static box. Model frame: x points OUT of the wall (towards the viewer),
y to the left, z up; the model origin is the centre of the code, on the back face of the plate
(the face touching the wall). The code is printed on the +x face.

Sizes (same for all plates, used by the detector node; keep them in sync with
config/qr_button.yaml -> qr_size):
  every code is QR version 2 (25 x 25 modules), error correction M (texts up to 26 bytes)
  CODE_SIZE   0.15 m  side of the black-and-white code without its white border
  border      4 modules of white on every side -> plate 0.15 * 33 / 25 = 0.198 m square

Needs the "qrcode" package (pure Python, not a system package; installed apart like the CAD
tool of D-015):
  python3 -m pip install --target ~/.venvs/qr/lib qrcode==7.4.2
Run (development PC, from the repository root):
  PYTHONPATH=~/.venvs/qr/lib python3 scripts/qr/make_qr_models.py
"""

import os

import qrcode
from PIL import Image

TARGET_TEXT = 'gas emergency button'

# model name -> text inside the code
PLATES = {
    'qr_gas_button': TARGET_TEXT,
    'qr_fire_extinguisher': 'fire extinguisher',
    'qr_electrical_panel': 'electrical panel',
    'qr_water_valve': 'water valve',
    'qr_gas_meter': 'gas meter',
    # near-misses for the hard tests: start like the target text but are not it
    'qr_gas_emergency': 'gas emergency',
    'qr_gas_button_old': 'gas emergency button old',
}

VERSION = 2            # 25 x 25 modules
MODULES = 17 + 4 * VERSION
BORDER = 4             # white modules around the code (QR standard quiet zone)
CODE_SIZE = 0.15       # [m] side of the code without the border
THICKNESS = 0.005      # [m] plate thickness
PX_PER_MODULE = 16     # texture resolution

PLATE_SIZE = CODE_SIZE * (MODULES + 2 * BORDER) / MODULES

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                    'src', 'gas_robot_bringup', 'models')


def code_image(text):
    qr = qrcode.QRCode(version=VERSION, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=PX_PER_MODULE, border=BORDER)
    qr.add_data(text)
    qr.make(fit=False)            # raises if the text does not fit version 2
    return qr.make_image(fill_color='black', back_color='white').convert('L')


MATERIAL = """material {name}/Code
{{
  technique
  {{
    pass
    {{
      ambient 1 1 1 1
      diffuse 1 1 1 1
      specular 0 0 0 1 1
      texture_unit
      {{
        texture {name}.png
        filtering none
      }}
    }}
  }}
}}
"""

CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>QR-code plate "{text}" ({size:.3f} m square, code {code:.2f} m), made by
    scripts/qr/make_qr_models.py (M5.9 N, D-016).</description>
</model>
"""

SDF = """<?xml version="1.0"?>
<!-- QR-code plate "{text}" (M5.9 N, D-016), made by scripts/qr/make_qr_models.py: do not
     edit by hand. Model frame: x out of the wall, y left, z up; origin = centre of the code on
     the back face (place the model on the wall surface, x pointing into the room). -->
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="plate">
      <pose>{half_t:.4f} 0 0 0 0 0</pose>
      <collision name="collision">
        <geometry><box><size>{t:.4f} {size:.4f} {size:.4f}</size></box></geometry>
      </collision>
      <visual name="code">
        <geometry><box><size>{t:.4f} {size:.4f} {size:.4f}</size></box></geometry>
        <material>
          <script>
            <uri>model://{name}/materials/scripts</uri>
            <uri>model://{name}/materials/textures</uri>
            <name>{name}/Code</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def main():
    for name, text in PLATES.items():
        folder = os.path.join(ROOT, name)
        os.makedirs(os.path.join(folder, 'materials', 'scripts'), exist_ok=True)
        os.makedirs(os.path.join(folder, 'materials', 'textures'), exist_ok=True)
        img = code_image(text)
        expected = (MODULES + 2 * BORDER) * PX_PER_MODULE
        assert img.size == (expected, expected), (name, img.size)
        img.save(os.path.join(folder, 'materials', 'textures', name + '.png'))
        with open(os.path.join(folder, 'materials', 'scripts', name + '.material'), 'w') as f:
            f.write(MATERIAL.format(name=name))
        with open(os.path.join(folder, 'model.config'), 'w') as f:
            f.write(CONFIG.format(name=name, text=text, size=PLATE_SIZE, code=CODE_SIZE))
        with open(os.path.join(folder, 'model.sdf'), 'w') as f:
            f.write(SDF.format(name=name, text=text, t=THICKNESS, half_t=THICKNESS / 2,
                               size=PLATE_SIZE))
        print(f'{name:22s} "{text}"  plate {PLATE_SIZE:.3f} m, code {CODE_SIZE} m')


if __name__ == '__main__':
    Image.MAX_IMAGE_PIXELS = None
    main()
