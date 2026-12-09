# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Parameterised generation of rigid grasp test objects.

An object library is declared in a YAML file (``config/object_library.yaml``)
as families of one shape, each with lists of dimensions, masses and friction
coefficients; every combination is one object. The generator turns each
object into an MJCF file with a deterministic name and content, so the same
declaration always yields byte-identical files, and records a manifest of
the files' SHA-256 digests. ``--check`` regenerates in memory and compares
with the committed files.

Every generated object has a free joint ``object_joint`` on body ``object``,
like the original four objects, and is attached to a gripper scene by
grasping_simulation.scenes. Unlike those four, a generated object's geom has
contact priority 2: in MuJoCo the higher-priority geom of a contact supplies
its friction, solref and solimp, so the declared friction coefficient (and
the library's contact softness) applies against both grippers' pads. (With
the original objects, at priority 0, the Robotiq pads' own priority 1 makes
their friction apply and the object's is ignored; against the Franka pads
the larger of the two coefficients applies.)

The four original objects (``scenes.OBJECTS``) are not generated and not
changed. This module has no ROS dependency.

Usage::

    # from ros2_ws/src/grasping_simulation (the source tree):
    python -m grasping_simulation.object_library --write   # regenerate files
    python -m grasping_simulation.object_library --check   # verify them
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import itertools
import json
import math
from pathlib import Path
import sys
from typing import Any

import yaml

SCHEMA = 'object-library/1'
PACKAGE = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = PACKAGE / 'config' / 'object_library.yaml'
SHAPES = ('cylinder', 'box', 'box_diagonal', 'capsule', 'sphere')
PRIORITY = 2  # above the Robotiq pads' priority 1


@dataclass(frozen=True)
class ObjectSpec:
    """One generated object, in SI units."""

    name: str
    family: str
    shape: str
    size: float  # m: diameter (cylinder, capsule, sphere) or side length (boxes)
    height: float  # m, overall
    mass: float  # kg
    friction: float  # sliding coefficient of every contact of the object

    @property
    def width(self) -> float:
        """Return the extent across the closing direction (m)."""
        if self.shape == 'box_diagonal':
            return self.size * math.sqrt(2.0)
        return self.size

    def geom(self) -> tuple[str, str]:
        """Return the geom's type and MuJoCo size attribute."""
        half = self.height / 2
        if self.shape == 'cylinder':
            return 'cylinder', _numbers(self.size / 2, half)
        if self.shape in ('box', 'box_diagonal'):
            return 'box', _numbers(self.size / 2, self.size / 2, half)
        if self.shape == 'capsule':
            return 'capsule', _numbers(self.size / 2, half - self.size / 2)
        return 'sphere', _numbers(self.size / 2)


@dataclass(frozen=True)
class Library:
    """A declared object library."""

    version: str
    directory: str  # generated files, relative to the package's mjcf/objects
    contact: dict[str, str]  # solref, solimp of every generated geom
    limits: dict[str, float]
    objects: tuple[ObjectSpec, ...]

    def get(self, name: str) -> ObjectSpec:
        """Return the object ``name``; raise KeyError if it is not declared."""
        for spec in self.objects:
            if spec.name == name:
                return spec
        raise KeyError(name)

    @property
    def names(self) -> list[str]:
        """Return the object names in declaration order."""
        return [spec.name for spec in self.objects]


def _numbers(*values: float) -> str:
    return ' '.join(f'{value:.6g}' for value in values)


def _millimetres(value: float) -> int:
    return round(value * 1000)


def object_name(family: str, size: float, height: float, mass: float, friction: float) -> str:
    """Return the deterministic name of an object from its parameters."""
    return (
        f'{family}_s{_millimetres(size):03d}_h{_millimetres(height):03d}'
        f'_m{round(mass * 1000):04d}_f{round(friction * 100):03d}'
    )


def _expand(family: str, declaration: dict[str, Any]) -> list[ObjectSpec]:
    shape = declaration['shape']
    if shape not in SHAPES:
        raise ValueError(f'{family}: unknown shape {shape!r}; choose one of {list(SHAPES)}')
    sizes = declaration['sizes']
    heights = declaration.get('heights')
    specs = []
    for size, height, mass, friction in itertools.product(
        sizes, heights or [None], declaration['masses'], declaration['frictions']
    ):
        if shape == 'sphere':
            height = size
        elif height is None:
            raise ValueError(f'{family}: heights are required for {shape}')
        specs.append(
            ObjectSpec(
                object_name(family, size, height, mass, friction),
                family,
                shape,
                float(size),
                float(height),
                float(mass),
                float(friction),
            )
        )
    return specs


def validate(spec: ObjectSpec, limits: dict[str, float]) -> list[str]:
    """Return why ``spec`` is outside the library limits (empty if valid)."""
    problems = []
    if not limits['min_width'] <= spec.width <= limits['max_width']:
        problems.append(
            f'width {spec.width:.4f} m outside [{limits["min_width"]}, {limits["max_width"]}]'
        )
    if not limits['min_height'] <= spec.height <= limits['max_height']:
        problems.append(
            f'height {spec.height:.4f} m outside [{limits["min_height"]}, {limits["max_height"]}]'
        )
    if not limits['min_mass'] <= spec.mass <= limits['max_mass']:
        problems.append(
            f'mass {spec.mass} kg outside [{limits["min_mass"]}, {limits["max_mass"]}]'
        )
    if not limits['min_friction'] <= spec.friction <= limits['max_friction']:
        problems.append(
            f'friction {spec.friction} outside '
            f'[{limits["min_friction"]}, {limits["max_friction"]}]'
        )
    if spec.shape == 'capsule' and spec.height <= spec.size:
        problems.append('a capsule must be taller than its diameter')
    return problems


def load_library(path: Path = DEFAULT_CONFIG) -> Library:
    """Load and validate the library declaration at ``path``."""
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    if document.get('schema') != SCHEMA:
        raise ValueError(f'{path}: schema must be {SCHEMA!r}, got {document.get("schema")!r}')
    limits = {key: float(value) for key, value in document['limits'].items()}
    specs: list[ObjectSpec] = []
    for family, declaration in document['families'].items():
        specs.extend(_expand(family, declaration))
    names = [spec.name for spec in specs]
    duplicates = sorted({name for name in names if names.count(name) > 1})
    if duplicates:
        raise ValueError(f'{path}: duplicate objects {duplicates}')
    problems = {spec.name: validate(spec, limits) for spec in specs}
    problems = {name: issues for name, issues in problems.items() if issues}
    if problems:
        raise ValueError(f'{path}: objects outside the limits: {problems}')
    contact = {key: str(value) for key, value in document['contact'].items()}
    return Library(
        str(document['version']), str(document['directory']), contact, limits, tuple(specs)
    )


def object_mjcf(spec: ObjectSpec, library: Library) -> str:
    """Return the MJCF text of ``spec`` (deterministic)."""
    geom_type, size = spec.geom()
    # A deterministic colour per family, so that families are told apart.
    digest = hashlib.sha256(spec.family.encode()).digest()
    rgba = _numbers(*(0.3 + 0.6 * byte / 255 for byte in digest[:3]), 1.0)
    # 45 degrees about z as a quaternion: unlike euler, independent of the
    # compiler's angle unit (degrees in this file, radians in the scenes).
    eighth = math.pi / 8
    quaternion = _numbers(math.cos(eighth), 0.0, 0.0, math.sin(eighth))
    orientation = f' quat="{quaternion}"' if spec.shape == 'box_diagonal' else ''
    return f"""<!--
  Copyright 2026 Aditya Bhatia
  SPDX-License-Identifier: MIT

  Generated by grasping_simulation.object_library from config/object_library.yaml
  (library {library.version}). Do not edit: change the declaration and regenerate.

  Object "{spec.name}": {spec.shape}, size {spec.size:g} m, height {spec.height:g} m,
  width across the fingers {spec.width:.4g} m, mass {spec.mass:g} kg, friction {spec.friction:g}
  (contact priority {PRIORITY}: this friction applies against every pad).
-->
<mujoco model="{spec.name}">
  <worldbody>
    <body name="object">
      <freejoint name="object_joint"/>
      <geom name="object_geom" type="{geom_type}" size="{size}" mass="{spec.mass:g}"{orientation}
        friction="{spec.friction:g} 0.005 0.0001" priority="{PRIORITY}"
        solref="{library.contact['solref']}" solimp="{library.contact['solimp']}"
        rgba="{rgba}"/>
    </body>
  </worldbody>
</mujoco>
"""


def generated_files(library: Library) -> dict[str, str]:
    """Return {file name: MJCF text} of every object, plus the manifest."""
    files = {f'{spec.name}.xml': object_mjcf(spec, library) for spec in library.objects}
    manifest = {
        'schema': SCHEMA,
        'version': library.version,
        'objects': {
            spec.name: {
                'file': f'{spec.name}.xml',
                'sha256': hashlib.sha256(files[f'{spec.name}.xml'].encode()).hexdigest(),
                'family': spec.family,
                'shape': spec.shape,
                'size_m': spec.size,
                'width_m': round(spec.width, 6),
                'height_m': spec.height,
                'mass_kg': spec.mass,
                'friction': spec.friction,
            }
            for spec in library.objects
        },
    }
    files['manifest.json'] = json.dumps(manifest, indent=2, sort_keys=True) + '\n'
    return files


def output_directory(library: Library, mjcf_dir: Path | None = None) -> Path:
    """Return where ``library``'s files are (source or installed mjcf directory)."""
    return (mjcf_dir or PACKAGE / 'mjcf') / 'objects' / library.directory


def check(library: Library, directory: Path) -> list[str]:
    """Return the differences between the generated and the existing files."""
    expected = generated_files(library)
    existing = {path.name for path in directory.glob('*')} if directory.is_dir() else set()
    problems = [f'missing {name}' for name in sorted(set(expected) - existing)]
    problems += [f'not declared {name}' for name in sorted(existing - set(expected))]
    for name in sorted(set(expected) & existing):
        if (directory / name).read_text(encoding='utf-8') != expected[name]:
            problems.append(f'differs {name}')
    return problems


def write(library: Library, directory: Path) -> None:
    """Write every generated file into ``directory`` (removing undeclared ones)."""
    directory.mkdir(parents=True, exist_ok=True)
    files = generated_files(library)
    for path in directory.glob('*'):
        if path.name not in files:
            path.unlink()
    for name, text in files.items():
        (directory / name).write_text(text, encoding='utf-8')


def main(argv: list[str] | None = None) -> int:
    """Write or check the generated object files."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--write', action='store_true', help='regenerate the files')
    action.add_argument('--check', action='store_true', help='compare with the files')
    arguments = parser.parse_args(argv)
    library = load_library(arguments.config)
    directory = output_directory(library)
    if arguments.write:
        write(library, directory)
        print(f'{len(library.objects)} objects written to {directory}')
        return 0
    problems = check(library, directory)
    for problem in problems:
        print(problem, file=sys.stderr)
    print(f'{len(library.objects)} objects; {len(problems)} differences')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
