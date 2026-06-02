"""Convert the WujiHand URDF to a NON-instanceable USD (required for contact sensors)."""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Convert WujiHand URDF to a non-instanceable USD.")
parser.add_argument("input", type=str, help="Path to the input URDF file.")
parser.add_argument("output", type=str, help="Path to store the output USD file.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import os

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg

cfg = UrdfConverterCfg(
    asset_path=os.path.abspath(args_cli.input),
    usd_dir=os.path.dirname(os.path.abspath(args_cli.output)),
    usd_file_name=os.path.basename(args_cli.output),
    fix_base=True,             # hand base fixed in the world
    merge_fixed_joints=True,   # fold tip_link collision into link4 (the contact body)
    make_instanceable=False,   # the whole point: non-instanceable so contact sensors work
    collider_type="convex_decomposition",  # tighter collision fit (avoids convex-hull rest-pose penetration)
    force_usd_conversion=True,
    joint_drive=UrdfConverterCfg.JointDriveCfg(
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=1.0, damping=0.1),
        target_type="position",
    ),
)

converter = UrdfConverter(cfg)
print("-" * 80)
print(f"[DONE] Non-instanceable USD generated at: {converter.usd_path}")
print("-" * 80)

simulation_app.close()
