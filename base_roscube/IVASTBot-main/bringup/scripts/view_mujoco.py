#!/usr/bin/env python3
"""Open the iVASTBot URDF in the MuJoCo interactive viewer."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path


def _bringup_share() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("bringup"))
    except Exception:
        return Path(__file__).resolve().parents[1]


def _xacro_to_urdf(xacro_path: Path) -> str:
    result = subprocess.run(
        ["xacro", str(xacro_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout


def _prepare_urdf(xacro_path: Path, mesh_dir: Path) -> Path:
    urdf_text = _xacro_to_urdf(xacro_path)
    urdf_text = urdf_text.replace("package://bringup/meshes/", f"{mesh_dir}/")
    urdf_text = re.sub(r"<ros2_control[\s\S]*?</ros2_control>\s*", "", urdf_text)

    out = Path(tempfile.gettempdir()) / "ivastbot_mujoco.urdf"
    out.write_text(urdf_text)
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--xacro",
        type=Path,
        default=_bringup_share() / "urdf" / "ivastbot.urdf.xacro",
        help="Robot xacro file (default: bringup ivastbot.urdf.xacro)",
    )
    parser.add_argument(
        "--mesh-dir",
        type=Path,
        default=_bringup_share() / "meshes",
        help="Directory containing STL meshes",
    )
    args = parser.parse_args()

    if not args.xacro.is_file():
        print(f"Xacro not found: {args.xacro}", file=sys.stderr)
        return 1
    if not args.mesh_dir.is_dir():
        print(f"Mesh directory not found: {args.mesh_dir}", file=sys.stderr)
        return 1

    urdf_path = _prepare_urdf(args.xacro, args.mesh_dir)
    print(f"Prepared URDF: {urdf_path}")

    try:
        import mujoco
        import mujoco.viewer
    except ImportError:
        print("Install MuJoCo: pip install mujoco", file=sys.stderr)
        return 1

    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    data = mujoco.MjData(model)
    print(f"Loaded {model.nbody} bodies, {model.ngeom} geoms, {model.njnt} joints")
    mujoco.viewer.launch(model, data)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
