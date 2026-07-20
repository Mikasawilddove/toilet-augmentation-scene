#!/usr/bin/env python3
"""
Toilet Lighting Preset Switcher.

Runtime preset switching via temporary sublayer composition.
Does NOT modify start.usda or any formal lighting layer.

Usage:
  python3 toilet_lighting_preset.py --list
  python3 toilet_lighting_preset.py --preset dim --capture
  python3 toilet_lighting_preset.py --preset normal --restore
  python3 toilet_lighting_preset.py --preset warm --dry-run
  python3 toilet_lighting_preset.py --preset partial_failure --capture --output /tmp/caps
"""

import argparse
import json
import math
import os
import sys
import time
import hashlib
from datetime import datetime
from pathlib import Path

import yaml


def sha256_file(path):
    """Compute SHA256 of a file."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def resolve_path(base_dir, rel_path):
    """Resolve a relative path against the config file directory."""
    if os.path.isabs(rel_path):
        return rel_path
    return os.path.normpath(os.path.join(base_dir, rel_path))


# =============================================================================
# Pure-USD mode (no Isaac Sim required)
# =============================================================================


def dry_run(config_path, preset_name):
    """Print what WOULD be applied without opening Isaac Sim."""
    config = load_config(config_path)
    base_dir = os.path.dirname(os.path.abspath(config_path))

    if preset_name not in config["presets"]:
        print(f"ERROR: Unknown preset '{preset_name}'")
        print(f"Available: {list(config['presets'].keys())}")
        return 1

    preset = config["presets"][preset_name]
    layer_path = resolve_path(base_dir, os.path.join(config["presets_dir"], preset["layer"]))

    print(f"DRY RUN — preset '{preset_name}'")
    print(f"  Config:     {config_path}")
    print(f"  Layer:      {layer_path}")
    print(f"  Exists:     {os.path.exists(layer_path)}")
    print(f"  Scene:      {resolve_path(base_dir, config['scene'])}")
    print(f"  Auto Exp:   {config['render']['auto_exposure']}")
    print(f"  Renderer:   {config['render']['renderer']}")
    print()
    print("  Light overrides:")
    for path, attrs in preset["lights"].items():
        print(f"    {path}")
        for k, v in attrs.items():
            print(f"      {k}: {v}")
    print()
    print(f"  Cameras: {list(config['cameras'].keys())}")
    return 0


def load_config(config_path):
    """Load the YAML config."""
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def list_presets(config_path):
    """List all available presets."""
    config = load_config(config_path)
    print(f"Config: {config_path}")
    print(f"Scene:  {config['scene']}")
    print(f"Presets ({len(config['presets'])}):")
    print()
    for name, preset in config["presets"].items():
        print(f"  {name:20s} → {preset['layer']}")
        print(f"    {preset['description']}")
        print()


def verify_start_usda(config_path):
    """Verify start.usda hasn't been modified."""
    config = load_config(config_path)
    base_dir = os.path.dirname(os.path.abspath(config_path))
    scene_path = resolve_path(base_dir, config["scene"])

    if not os.path.exists(scene_path):
        print(f"ERROR: Scene not found: {scene_path}")
        return None

    h = sha256_file(scene_path)
    print(f"start.usda SHA256: {h}")
    print(f"start.usda path:   {scene_path}")
    return h


# =============================================================================
# Isaac Sim mode (headless rendering and capture)
# =============================================================================


def run_isaac_preset(config_path, preset_name, capture=False, output_dir=None, dryrun=False):
    """Run preset switching inside Isaac Sim headless."""
    if dryrun:
        return dry_run(config_path, preset_name)

    print(f"Starting Isaac Sim headless for preset '{preset_name}'...")
    print(f"Config: {config_path}")

    from omni.isaac.kit import SimulationApp
    CONFIG = {"headless": True, "open_usd": None}
    kit = SimulationApp(CONFIG)

    from pxr import Usd, UsdGeom, UsdLux, Sdf, Gf

    # Load config
    config = load_config(config_path)
    base_dir = os.path.dirname(os.path.abspath(config_path))

    if preset_name not in config["presets"]:
        print(f"ERROR: Unknown preset '{preset_name}'")
        kit.close()
        return 1

    preset = config["presets"][preset_name]
    scene_path = resolve_path(base_dir, config["scene"])
    layer_path = resolve_path(base_dir, os.path.join(config["presets_dir"], preset["layer"]))

    if not os.path.exists(scene_path):
        print(f"ERROR: Scene not found: {scene_path}")
        kit.close()
        return 1

    if not os.path.exists(layer_path):
        print(f"ERROR: Preset layer not found: {layer_path}")
        kit.close()
        return 1

    # Record start.usda hash (for verification it hasn't been modified)
    start_hash = sha256_file(scene_path)
    print(f"start.usda SHA256 (before): {start_hash}")

    # =========================================================================
    # Compose stage: start.usda (weak) + preset layer (strong).
    # Two-sublayer anonymous root. Preset layer has stronger opinions.
    # Does NOT modify any file on disk.
    # =========================================================================
    root_layer = Sdf.Layer.CreateAnonymous("preset-composition.usda")
    root_layer.subLayerPaths.append(scene_path)
    root_layer.subLayerPaths.append(layer_path)

    print(f"Composed: {os.path.basename(scene_path)} + {os.path.basename(layer_path)}")
    print(f"  [0] (weak)   {os.path.basename(scene_path)}")
    print(f"  [1] (strong) {os.path.basename(layer_path)} <-- PRESET")

    stage = Usd.Stage.Open(root_layer)
    if not stage:
        print("ERROR: Could not open composed stage")
        kit.close()
        return 1

    print()
    print(f"Composed stage ready: {scene_path} + {os.path.basename(layer_path)}")
    print()

    # =========================================================================
    # Read actual composed values
    # =========================================================================
    light_paths = list(preset["lights"].keys())
    actual_params = {}

    for lpath in light_paths:
        prim = stage.GetPrimAtPath(lpath)
        if not prim or not prim.IsValid():
            print(f"  WARNING: Light not found in composed stage: {lpath}")
            continue

        params = {}
        for attr_name in ["inputs:intensity", "inputs:exposure", "inputs:color",
                          "inputs:enableColorTemperature", "inputs:colorTemperature"]:
            attr = prim.GetAttribute(attr_name)
            if attr and attr.IsValid():
                val = attr.Get()
                if val is not None:
                    if hasattr(val, "__iter__") and not isinstance(val, str):
                        params[attr_name] = [round(float(v), 4) for v in val]
                    elif isinstance(val, float):
                        params[attr_name] = round(val, 4)
                    else:
                        params[attr_name] = val

        actual_params[lpath] = params
        print(f"  {lpath}")
        for k, v in params.items():
            print(f"    {k}: {v}")
        print()

    # =========================================================================
    # Capture screenshots
    # =========================================================================
    capture_results = {}
    if capture:
        if output_dir is None:
            output_dir = os.path.join(
                os.path.dirname(config_path), "..", "captures",
                f"preset_{preset_name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
            )
        os.makedirs(output_dir, exist_ok=True)

        print(f"\nCapturing screenshots to: {output_dir}")
        print(f"Resolution: {config['render']['resolution']}")
        print(f"Auto Exposure: {config['render']['auto_exposure']}")
        print()

        capture_results = capture_all_cameras(
            stage, config, output_dir, preset_name
        )

    # =========================================================================
    # Verify start.usda unchanged
    # =========================================================================
    end_hash = sha256_file(scene_path)
    start_usda_unchanged = (start_hash == end_hash)

    # =========================================================================
    # Assemble result
    # =========================================================================
    result = {
        "preset": preset_name,
        "timestamp": datetime.now().isoformat(),
        "config": config_path,
        "preset_layer": layer_path,
        "scene": scene_path,
        "start_usda_sha256_before": start_hash,
        "start_usda_sha256_after": end_hash,
        "start_usda_unchanged": start_usda_unchanged,
        "auto_exposure": config["render"]["auto_exposure"],
        "renderer": config["render"]["renderer"],
        "resolution": config["render"]["resolution"],
        "actual_params": actual_params,
        "expected_params": preset["lights"],
        "captures": capture_results,
    }

    # Write result JSON
    result_path = os.path.join(
        output_dir if capture else os.path.dirname(config_path),
        f"preset_result_{preset_name}.json",
    )
    with open(result_path, "w") as f:
        json.dump(result, f, indent=2, default=str)

    print(f"\nResult: {result_path}")
    print(f"start.usda unchanged: {start_usda_unchanged}")

    kit.close()
    return result


def capture_all_cameras(stage, config, output_dir, preset_name):
    """Capture screenshots from camera positions defined in config or create defaults."""
    import omni.timeline

    # Ensure cameras exist in the stage (create if missing)
    ensure_audit_cameras(stage, config)

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    time.sleep(1.0)  # Let renderer settle

    # Set render settings
    try:
        import carb
        s = carb.settings.get_settings()
        s.set("/rtx/rendermode", "PathTracing")
        s.set("/app/player/playSimulations", False)
    except Exception:
        pass

    results = {}
    for cam_name, cam_cfg in config["cameras"].items():
        print(f"  [{cam_name}] Camera: {cam_cfg['prim']}")
        img_path = _capture_camera(stage, cam_cfg, output_dir, preset_name, cam_name)
        if img_path:
            results[cam_name] = {"image": img_path, "resolution": cam_cfg["resolution"]}
            print(f"    → {img_path}")
        else:
            results[cam_name] = {"error": "Capture failed"}
            print(f"    FAILED")

    timeline.stop()
    return results


def ensure_audit_cameras(stage, config):
    """Create camera prims in the stage if they don't exist."""
    from pxr import UsdGeom, Gf, Sdf

    # Pre-defined camera positions based on scene geometry
    # (shenxinfu 841837 toilet scene, meters, Z-up)
    defaults = {
        "entrance": {
            "position": (3.0, 0.0, 1.6),
            "target": (-0.5, 0.0, 1.5),
        },
        "corridor": {
            "position": (0.5, -1.5, 1.6),
            "target": (1.5, 1.0, 1.5),
        },
        "stall": {
            "position": (2.5, 0.2, 1.3),
            "target": (1.0, -0.3, 1.2),
        },
    }

    for cam_name, cam_cfg in config["cameras"].items():
        cam_path = cam_cfg["prim"]
        prim = stage.GetPrimAtPath(cam_path)
        if prim and prim.IsValid():
            continue  # Already exists

        # Create camera
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.GetPrim().CreateAttribute("focalLength", Sdf.ValueTypeNames.Float).Set(24.0)
        cam.GetPrim().CreateAttribute("clippingRange", Sdf.ValueTypeNames.Float2).Set(
            Gf.Vec2f(0.1, 200.0)
        )
        cam.GetPrim().CreateAttribute("horizontalAperture", Sdf.ValueTypeNames.Float).Set(20.955)
        cam.GetPrim().CreateAttribute("verticalAperture", Sdf.ValueTypeNames.Float).Set(15.2908)

        # Set position from defaults
        d = defaults.get(cam_name, {"position": (0, 0, 1.5), "target": (1, 0, 1.5)})
        pos = d["position"]
        target = d["target"]

        UsdGeom.XformCommonAPI(cam).SetTranslate(pos)

        # Set orientation via rotateXYZ to look at target
        direction = Gf.Vec3d(target[0] - pos[0], target[1] - pos[1], target[2] - pos[2])
        direction.Normalize()
        # Compute yaw/pitch from direction
        yaw = math.degrees(math.atan2(direction[1], direction[0]))
        pitch = math.degrees(math.asin(direction[2]))
        UsdGeom.XformCommonAPI(cam).SetRotate((0, 90 - pitch, yaw))

        print(f"  Created camera: {cam_path} at {pos}")


def _capture_camera(stage, cam_cfg, output_dir, preset_name, cam_name):
    """Capture one screenshot from a camera prim."""
    try:
        from omni.syntheticdata import SyntheticData
    except ImportError:
        return None

    prim_path = cam_cfg["prim"]
    width, height = cam_cfg["resolution"]

    try:
        import omni.replicator.core as rep

        render_product = rep.create.render_product(prim_path, (width, height))
        if render_product is None:
            return None

        rgb_annot = rep.AnnotatorRegistry.get_annotator("LdrColor")
        if rgb_annot is None:
            return None

        rgb_annot.attach([render_product])

        for _ in range(15):
            rep.orchestrator.step(rt_subframes=4, pause=False)
            time.sleep(0.05)

        data = rgb_annot.get_data()
        if data is not None:
            import numpy as np
            from PIL import Image

            if len(data.shape) == 3 and data.shape[2] >= 3:
                img = data[:, :, :3]
                img = np.clip(img, 0, 255).astype(np.uint8)
                out_path = os.path.join(output_dir, f"{preset_name}_{cam_name}.png")
                Image.fromarray(img).save(out_path)
                rgb_annot.detach([render_product])
                return out_path

        rgb_annot.detach([render_product])
    except ImportError:
        pass
    except Exception as e:
        print(f"    replicator error: {e}")

    return None


# =============================================================================
# CLI
# =============================================================================


def main():
    parser = argparse.ArgumentParser(
        description="Toilet Lighting Preset Switcher",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s --list
  %(prog)s --preset dim --capture
  %(prog)s --preset normal --restore
  %(prog)s --preset warm --dry-run
  %(prog)s --preset partial_failure --capture --output /tmp/caps
        """,
    )
    parser.add_argument(
        "--config",
        default=os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "..", "config", "lighting_presets.yaml",
        ),
        help="Path to lighting_presets.yaml",
    )
    parser.add_argument("--preset", help="Preset name to apply")
    parser.add_argument("--list", action="store_true", help="List all available presets")
    parser.add_argument("--dry-run", action="store_true",
                        help="Print what would be applied without opening Isaac Sim")
    parser.add_argument("--capture", action="store_true",
                        help="Capture screenshots from all 3 cameras")
    parser.add_argument("--restore", action="store_true",
                        help="Restore NORMAL preset (alias for --preset normal)")
    parser.add_argument("--output", help="Output directory for captures")
    parser.add_argument("--verify", action="store_true",
                        help="Verify start.usda SHA256 hasn't changed")
    parser.add_argument("--repeat", type=int, default=1,
                        help="Number of times to apply the preset (for repeatability testing)")

    args = parser.parse_args()

    # Resolve config path
    config_path = os.path.abspath(args.config)
    if not os.path.exists(config_path):
        print(f"ERROR: Config not found: {config_path}")
        return 1

    # --list
    if args.list:
        list_presets(config_path)
        return 0

    # --verify
    if args.verify:
        h = verify_start_usda(config_path)
        if h is None:
            return 1
        return 0

    # --restore
    if args.restore:
        args.preset = "normal"

    # --preset required unless --list or --verify
    if not args.preset:
        print("ERROR: --preset, --list, or --verify required")
        parser.print_help()
        return 1

    # --dry-run (no Isaac Sim needed)
    if args.dry_run:
        return dry_run(config_path, args.preset)

    # --capture mode (requires Isaac Sim)
    results = []
    for i in range(args.repeat):
        if args.repeat > 1:
            print(f"\n{'='*60}")
            print(f"REPEAT {i+1}/{args.repeat}")
            print(f"{'='*60}")

        result = run_isaac_preset(
            config_path=config_path,
            preset_name=args.preset,
            capture=args.capture,
            output_dir=args.output,
            dryrun=False,
        )
        results.append(result)

    # Repeatability check
    if args.repeat > 1:
        print(f"\n{'='*60}")
        print(f"REPEATABILITY CHECK ({args.repeat} runs)")
        print(f"{'='*60}")

        # Compare actual_params across runs
        if len(results) >= 2:
            r0 = results[0].get("actual_params", {})
            all_identical = True
            for i, r in enumerate(results[1:], 1):
                rn = r.get("actual_params", {})
                if r0 != rn:
                    all_identical = False
                    print(f"  Run 0 vs Run {i}: DIFFERENT")
                else:
                    print(f"  Run 0 vs Run {i}: IDENTICAL")
            print(f"\n  Repeatability: {'PASS' if all_identical else 'FAIL'}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
