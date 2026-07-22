#!/usr/bin/env python3
"""Runtime lighting preset switcher for toilet_augmented_root.usda.

Usage (inside Isaac Sim Python):
    from tools.lighting_switcher import switch_lighting, LIGHTING_PRESETS
    switch_lighting("warm")  # switch to warm light

Only ONE lighting sublayer may be active at any time.
Uses Session Layer for sublayer substitution.
"""

import os
from pxr import Sdf

ROOT_USD = os.path.expanduser(
    "~/isaacsim/toilet_augmentation_work/toilet_augmented_root.usda"
)

LIGHTING_BASE = os.path.expanduser("~/mock_czs/toilet_environment")

LIGHTING_PRESETS = {
    "normal":  os.path.join(LIGHTING_BASE, "lighting_normal.usda"),
    "warm":    os.path.join(LIGHTING_BASE, "lighting_warm.usda"),
    "cold":    os.path.join(LIGHTING_BASE, "lighting_cold.usda"),
    "dim":     os.path.join(LIGHTING_BASE, "lighting_dim.usda"),
    "broken":  os.path.join(LIGHTING_BASE, "lighting_broken.usda"),
}

CURRENT_PRESET = "normal"


def switch_lighting(target: str) -> bool:
    """Switch to target lighting preset. Only ONE layer active at any time.

    Args:
        target: One of 'normal', 'warm', 'cold', 'dim', 'broken'.

    Returns:
        True on success.
    """
    import omni.usd
    global CURRENT_PRESET

    if target not in LIGHTING_PRESETS:
        print(f"[lighting] unknown preset: {target!r}, available: {list(LIGHTING_PRESETS)}")
        return False

    if target == CURRENT_PRESET:
        print(f"[lighting] already using {target!r}")
        return True

    target_path = LIGHTING_PRESETS[target]
    old_path = LIGHTING_PRESETS.get(CURRENT_PRESET)

    print(f"[lighting] switching {CURRENT_PRESET!r} -> {target!r}")
    print(f"[lighting]   target: {target_path}")

    try:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            print("[lighting] ERROR: no stage")
            return False

        root_layer = stage.GetRootLayer()
        sublayers = list(root_layer.subLayerPaths)

        # Find and remove all known lighting sublayers
        removed = 0
        for preset_name, preset_path in LIGHTING_PRESETS.items():
            if preset_path in sublayers:
                sublayers.remove(preset_path)
                removed += 1

        # Add target as the first sublayer (weakest opinion)
        sublayers.insert(0, target_path)

        # Apply new sublayer list
        root_layer.subLayerPaths = sublayers

        CURRENT_PRESET = target
        print(f"[lighting] switched to {target!r} (removed {removed} old layers, "
              f"sublayers now: {len(sublayers)})")
        return True

    except Exception as exc:
        print(f"[lighting] ERROR: {exc}")
        return False


def get_current_preset() -> str:
    return CURRENT_PRESET


def list_presets() -> list:
    return list(LIGHTING_PRESETS.keys())
