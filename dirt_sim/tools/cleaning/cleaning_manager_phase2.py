#!/usr/bin/env python3
"""CleaningManager Phase 2 — Single-stain opacity interaction prototype.

Controls dirt_water_01 opacity via OmniPBR inputs:opacity_constant.
Uses CleaningBrushAnchor world poses for footprint overlap detection.

Usage (inside Isaac Sim):
    from dirt_sim.tools.cleaning.cleaning_manager_phase2 import CleaningManager
    mgr = CleaningManager()
    mgr.initialize()
    mgr.set_cleaning_enabled(True)
    # ... in update loop ...
    mgr.update(dt)
"""

import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Tuple

import numpy as np
from pxr import Sdf, Usd, UsdGeom, UsdShade


# ── Configuration ──────────────────────────────────────────────────────────

class ManagerState(Enum):
    INITIALIZED = "INITIALIZED"
    DISABLED = "DISABLED"
    ENABLED_NO_CONTACT = "ENABLED_NO_CONTACT"
    ENABLED_CONTACT = "ENABLED_CONTACT"
    FULLY_CLEAN = "FULLY_CLEAN"
    RESETTING = "RESETTING"
    ERROR = "ERROR"


@dataclass
class CleaningConfig:
    """Phase 2 opacity cleaning configuration."""
    # Stain
    stain_prim_path: str = "/Root/Augmentation_01/dirt/dirt_water_01"
    stain_material_path: str = "/Root/Augmentation_01/dirt/Looks/water_dirt"
    stain_shader_path: str = "/Root/Augmentation_01/dirt/Looks/water_dirt/Shader"
    opacity_attr_name: str = "inputs:opacity_constant"

    # Brush anchors (parented to wheel links)
    brush_anchor_paths: List[str] = field(default_factory=lambda: [
        "/World/robots/x/mecanum730_xms5_gripper/wheel_fl_link/CleaningBrushAnchor_FL",
        "/World/robots/x/mecanum730_xms5_gripper/wheel_fr_link/CleaningBrushAnchor_FR",
        "/World/robots/x/mecanum730_xms5_gripper/wheel_rl_link/CleaningBrushAnchor_RL",
        "/World/robots/x/mecanum730_xms5_gripper/wheel_rr_link/CleaningBrushAnchor_RR",
    ])

    # Footprint (rectangle)
    footprint_type: str = "rectangle"
    footprint_half_x: float = 0.040   # length/2 along travel direction
    footprint_half_y: float = 0.025   # width/2 along brush axis

    # Cleaning parameters
    clean_rate_per_second: float = 0.20
    minimum_overlap_ratio: float = 0.05
    update_hz: float = 10.0

    # Metadata
    geometry_source: str = "SIMULATED_PROXY"
    backend_used: str = "physx_wheels"
    visual_only: bool = True


# ── Footprint overlap detection ────────────────────────────────────────────

def _world_to_stain_local(world_point, stain_world_t):
    """World → stain local coordinates (inverse transform)."""
    return (world_point[0] - stain_world_t[0],
            world_point[1] - stain_world_t[1],
            world_point[2] - stain_world_t[2])


def _compute_overlap_ratio(
    anchor_world_xy: Tuple[float, float],
    anchor_heading: float,
    half_x: float, half_y: float,
    stain_world_xy: Tuple[float, float],
    stain_half: float = 0.5,
) -> float:
    """Compute rectangle-rectangle overlap ratio.

    Anchor footprint: axis-aligned rect in local frame, rotated by heading,
    centered at anchor_world_xy. Stain: unit quad [-0.5,0.5]² in local frame,
    centered at stain_world_xy with identity rotation.
    Returns overlap_area / footprint_area in [0, 1].
    """
    import math
    footprint_area = (2 * half_x) * (2 * half_y)
    if footprint_area <= 0:
        return 0.0

    # Transform anchor to stain local frame
    alx = anchor_world_xy[0] - stain_world_xy[0]
    aly = anchor_world_xy[1] - stain_world_xy[1]

    # Anchor footprint corners in world frame (axis-aligned, then rotated)
    cos_h = math.cos(anchor_heading)
    sin_h = math.sin(anchor_heading)
    local_corners = [
        (-half_x, -half_y), (half_x, -half_y),
        (half_x, half_y), (-half_x, half_y),
    ]
    world_corners = []
    for lx, ly in local_corners:
        wx = anchor_world_xy[0] + lx * cos_h - ly * sin_h
        wy = anchor_world_xy[1] + lx * sin_h + ly * cos_h
        world_corners.append((wx, wy))

    # Transform to stain local
    stain_corners = []
    for wx, wy in world_corners:
        stain_corners.append((wx - stain_world_xy[0], wy - stain_world_xy[1]))

    # Stain local bounds: [-0.5, 0.5] in X and Y
    s_min_x, s_max_x = -stain_half, stain_half
    s_min_y, s_max_y = -stain_half, stain_half

    # Compute overlap using SAT (separating axis theorem) for 2D rectangles
    # Simple approximation: check if any corner is inside, or use polygon clipping
    # For rectangles, overlap in X and Y axes:
    a_min_x = min(c[0] for c in stain_corners)
    a_max_x = max(c[0] for c in stain_corners)
    a_min_y = min(c[1] for c in stain_corners)
    a_max_y = max(c[1] for c in stain_corners)

    # Overlap in X and Y
    ox_min = max(a_min_x, s_min_x)
    ox_max = min(a_max_x, s_max_x)
    oy_min = max(a_min_y, s_min_y)
    oy_max = min(a_max_y, s_max_y)

    if ox_min >= ox_max or oy_min >= oy_max:
        return 0.0

    overlap_area = (ox_max - ox_min) * (oy_max - oy_min)
    return min(1.0, overlap_area / footprint_area)


# ── Cleaning Manager ───────────────────────────────────────────────────────

class CleaningManager:
    """Manages single-stain opacity cleaning via OmniPBR opacity_constant."""

    def __init__(self, config: Optional[CleaningConfig] = None):
        self.config = config or CleaningConfig()
        self.state = ManagerState.INITIALIZED
        self._cleaning_enabled = False
        self._remaining_dirt_ratio = 1.0
        self._contact_active = False
        self._effective_contact_time = 0.0
        self._original_opacity: Optional[float] = None
        self._original_material_binding: Optional[str] = None
        self._active_brushes: List[str] = []
        self._max_overlap_ratio = 0.0
        self._stain_world_xy: Tuple[float, float] = (0.0, 0.0)
        self._last_update_time: Optional[float] = None
        self._ros_node = None
        print("[CleaningManager] created, state=INITIALIZED")

    # ── Initialize ─────────────────────────────────────────────────────

    def initialize(self) -> bool:
        """Read current material state and save original values."""
        import omni.usd
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            self.state = ManagerState.ERROR
            print("[CleaningManager] ERROR: no stage")
            return False

        # Verify stain prim
        stain_path = self.config.stain_prim_path
        stain_prim = stage.GetPrimAtPath(stain_path)
        if not stain_prim or not stain_prim.IsValid():
            self.state = ManagerState.ERROR
            print(f"[CleaningManager] ERROR: stain prim not found: {stain_path}")
            return False

        # Read stain world transform (assume identity rotation, unit scale)
        xform = UsdGeom.Xformable(stain_prim)
        ops = xform.GetOrderedXformOps()
        stain_tx, stain_ty = 0.0, 0.0
        for op in ops:
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                v = op.Get()
                stain_tx, stain_ty = float(v[0]), float(v[1])
        self._stain_world_xy = (stain_tx, stain_ty)

        # Read shader + original opacity
        shader_path = self.config.stain_shader_path
        shader_prim = stage.GetPrimAtPath(shader_path)
        if not shader_prim or not shader_prim.IsValid():
            # Try to find shader through material
            mat_path = self.config.stain_material_path
            mat_prim = stage.GetPrimAtPath(mat_path)
            if mat_prim and mat_prim.IsValid():
                for child in mat_prim.GetChildren():
                    if child.GetTypeName() == "Shader":
                        shader_path = str(child.GetPath())
                        shader_prim = child
                        break
        if not shader_prim or not shader_prim.IsValid():
            self.state = ManagerState.ERROR
            print(f"[CleaningManager] ERROR: shader not found")
            return False

        attr_name = self.config.opacity_attr_name
        attr = shader_prim.GetAttribute(attr_name)
        if not attr or not attr.IsValid():
            # Try creating it in session layer
            attr = shader_prim.CreateAttribute(
                attr_name, Sdf.ValueTypeNames.Float, custom=False)
            if not attr:
                self.state = ManagerState.ERROR
                print(f"[CleaningManager] ERROR: cannot access or create {attr_name}")
                return False
            attr.Set(1.0)

        self._original_opacity = float(attr.Get() if attr.Get() is not None else 1.0)
        print(f"[CleaningManager] initialized: stain={stain_path}, "
              f"shader={shader_path}, opacity_attr={attr_name}, "
              f"original_opacity={self._original_opacity:.3f}, "
              f"stain_world=({stain_tx:.3f},{stain_ty:.3f})")

        self.state = ManagerState.DISABLED
        return True

    # ── Control ────────────────────────────────────────────────────────

    def set_cleaning_enabled(self, enabled: bool):
        self._cleaning_enabled = enabled
        if not enabled:
            if self.state not in (ManagerState.ERROR, ManagerState.INITIALIZED,
                                   ManagerState.RESETTING, ManagerState.FULLY_CLEAN):
                self.state = ManagerState.DISABLED

    def reset_stain(self) -> bool:
        """Restore original opacity and state."""
        self.state = ManagerState.RESETTING
        self._remaining_dirt_ratio = 1.0
        self._contact_active = False
        self._effective_contact_time = 0.0
        self._active_brushes = []
        self._max_overlap_ratio = 0.0

        if self._original_opacity is not None:
            self._write_opacity(self._original_opacity)

        self.state = ManagerState.DISABLED if not self._cleaning_enabled else ManagerState.ENABLED_NO_CONTACT
        return True

    def shutdown(self):
        """Clean up resources."""
        if self._ros_node is not None:
            try:
                self._ros_node.destroy_node()
            except Exception:
                pass
            self._ros_node = None
        self.state = ManagerState.INITIALIZED

    # ── Update ─────────────────────────────────────────────────────────

    def update(self, dt: Optional[float] = None):
        """Main update: read anchors, compute overlap, apply cleaning."""
        if self.state in (ManagerState.ERROR, ManagerState.INITIALIZED):
            return

        import omni.usd
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return

        if dt is None:
            now = time.monotonic()
            dt = now - self._last_update_time if self._last_update_time else 0.0
            self._last_update_time = now
        dt = max(0.0, min(0.2, dt))  # clamp dt

        # Read anchor positions
        active_brushes = []
        max_overlap = 0.0
        robot_x, robot_y = 0.0, 0.0

        for anchor_path in self.config.brush_anchor_paths:
            prim = stage.GetPrimAtPath(anchor_path)
            if not prim or not prim.IsValid():
                continue
            xform = UsdGeom.Xformable(prim)
            # Compute world transform
            world_t = xform.ComputeLocalToWorldTransform(0.0)
            wx = world_t[3][0] if len(world_t) > 3 else 0.0
            wy = world_t[3][1] if len(world_t) > 3 else 0.0
            # Robot root position (approximate from odom-like reading)
            robot_x, robot_y = wx, wy  # simplified

            overlap = _compute_overlap_ratio(
                (wx, wy), 0.0,  # heading=0 for axis-aligned
                self.config.footprint_half_x,
                self.config.footprint_half_y,
                self._stain_world_xy,
            )
            if overlap >= self.config.minimum_overlap_ratio:
                active_brushes.append(anchor_path.split("/")[-1])
                max_overlap = max(max_overlap, overlap)

        self._active_brushes = active_brushes
        self._max_overlap_ratio = max_overlap
        self._contact_active = len(active_brushes) > 0

        # Update state
        if self._cleaning_enabled:
            if self._contact_active:
                if self.state != ManagerState.ENABLED_CONTACT:
                    self.state = ManagerState.ENABLED_CONTACT
                # Apply cleaning
                contact_factor = min(1.0, max_overlap)
                delta = self.config.clean_rate_per_second * dt * contact_factor
                self._effective_contact_time += dt
                self._remaining_dirt_ratio = max(0.0, self._remaining_dirt_ratio - delta)
                if self._remaining_dirt_ratio <= 0.0:
                    self._remaining_dirt_ratio = 0.0
                    self.state = ManagerState.FULLY_CLEAN
                # Write opacity
                if self._original_opacity is not None:
                    new_opacity = self._original_opacity * self._remaining_dirt_ratio
                    self._write_opacity(new_opacity)
            else:
                if self.state not in (ManagerState.FULLY_CLEAN, ManagerState.RESETTING):
                    self.state = ManagerState.ENABLED_NO_CONTACT
        else:
            if self.state not in (ManagerState.FULLY_CLEAN, ManagerState.RESETTING):
                self.state = ManagerState.DISABLED

    # ── Internal ───────────────────────────────────────────────────────

    def _write_opacity(self, value: float):
        """Write opacity_constant to the shader prim."""
        import omni.usd
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        shader_prim = stage.GetPrimAtPath(self.config.stain_shader_path)
        if not shader_prim or not shader_prim.IsValid():
            return
        attr = shader_prim.GetAttribute(self.config.opacity_attr_name)
        if attr and attr.IsValid():
            attr.Set(float(value))

    # ── Query ──────────────────────────────────────────────────────────

    def get_remaining_dirt_ratio(self) -> float:
        return self._remaining_dirt_ratio

    def get_contact_state(self) -> bool:
        return self._contact_active

    def get_state(self) -> str:
        return self.state.value


# ── ROS2 Bridge (optional) ─────────────────────────────────────────────────
# Only if rclpy is available in the Isaac Sim Python environment.

def _create_ros_interface(manager: CleaningManager):
    """Create ROS2 pub/sub/services for CleaningManager."""
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool as BoolMsg, Float32
        from std_srvs.srv import SetBool, Trigger
    except ImportError:
        print("[CleaningManager] ROS2 not available, running without ROS interface")
        return

    class _CleaningROSNode(Node):
        def __init__(self, mgr):
            super().__init__('cleaning_manager_phase2')
            self._mgr = mgr
            qos = 10
            self._enabled_sub = self.create_subscription(
                BoolMsg, '/cleaning/enabled',
                self._enabled_cb, qos)
            self._ratio_pub = self.create_publisher(Float32, '/cleaning/remaining_ratio', qos)
            self._contact_pub = self.create_publisher(BoolMsg, '/cleaning/contact_active', qos)
            self._set_enabled_srv = self.create_service(
                SetBool, '/cleaning/set_enabled', self._set_enabled_cb)
            self._reset_srv = self.create_service(
                Trigger, '/cleaning/reset_stain', self._reset_cb)
            self._timer = self.create_timer(0.5, self._publish_state)

        def _enabled_cb(self, msg):
            self._mgr.set_cleaning_enabled(msg.data)

        def _set_enabled_cb(self, request, response):
            self._mgr.set_cleaning_enabled(request.data)
            response.success = True
            return response

        def _reset_cb(self, request, response):
            ok = self._mgr.reset_stain()
            response.success = ok
            return response

        def _publish_state(self):
            self._ratio_pub.publish(Float32(data=float(self._mgr.get_remaining_dirt_ratio())))
            self._contact_pub.publish(BoolMsg(data=self._mgr.get_contact_state()))

    manager._ros_node = _CleaningROSNode(manager)
    print("[CleaningManager] ROS2 interface created")
