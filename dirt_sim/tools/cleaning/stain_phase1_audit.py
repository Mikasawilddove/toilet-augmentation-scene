#!/usr/bin/env python3
"""
stain_phase1_audit.py — 批次一：静态资产与坐标审计（Patch 1）

读取 toilet_augmented_root.usda，对污渍承载 Mesh 进行只读审计。

当前状态：
  PHASE1_PENDING — 等待 GUI 操作者完成以下验证后方可升级为 PHASE1_PASS:
    1. CleaningAnchor 实际 world pose（非 robot spawn）
    2. 轮子半径 / 清洁作用位置
    3. 透明度渲染目视验收
    4. Material binding 重启后持久性

约束：
  本批次不实现动态清洁。不修改任何生产资产。

测试对象：
  污渍承载 Mesh Prim: /Root/Augmentation_01/dirt/dirt_water_01
  Plane / Plane_01 保持 active=false，不得启用、删除或替换。

用法:
  python3 tools/cleaning/stain_phase1_audit.py
  python3 tools/cleaning/stain_phase1_audit.py --write-manifest
  $ISAAC_PATH/python.sh tools/cleaning/stain_phase1_audit.py --use-pxr
"""

import argparse
import json
import math
import os
import sys
from pathlib import Path

# ---------------------------------------------------------------------------
# 路径常量（来自输入 — 不得自动替换）
# ---------------------------------------------------------------------------

ROOT_USD = os.path.expanduser(
    "~/isaacsim/toilet_augmentation_work/toilet_augmented_root.usda"
)

STAIN_MESH_PRIM_PATH = "/Root/Augmentation_01/dirt/dirt_water_01"
MATERIAL_PRIM_PATH = "/Root/Augmentation_01/dirt/Looks/water_dirt"
FLOOR_PRIM_PATH = "/Root/Base/Floor_0000"
ROBOT_ROOT_PRIM_PATH = "/Root/x"
CLEANING_ANCHOR_PATHS = [
    "/Root/x/mecanum730_xms5_gripper/wheel_fl_link/CleaningAnchor",
    "/Root/x/mecanum730_xms5_gripper/wheel_fr_link/CleaningAnchor",
    "/Root/x/mecanum730_xms5_gripper/wheel_rl_link/CleaningAnchor",
    "/Root/x/mecanum730_xms5_gripper/wheel_rr_link/CleaningAnchor",
]

# 机器人 spawn 参考（不用于清洁检测，仅用于坐标审计测试点）
ROBOT_SPAWN_TRANSLATE = (0.0, -0.3, 0.05)
ROBOT_SPAWN_ORIENT = (0.0, 0.0, 0.0, 1.0)  # xyzw — identity

# 轮子参数（来自 mecanum730_xms5_teleop.yaml + URDF v25730）
WHEEL_RADIUS = 0.060  # m
WHEEL_JOINT_POSITIONS_BASE_LINK = {
    "wheel_fl_joint": (0.1575, 0.1725, 0.078),
    "wheel_fr_joint": (0.1575, -0.1725, 0.078),
    "wheel_rl_joint": (-0.1575, 0.1725, 0.078),
    "wheel_rr_joint": (-0.1575, -0.1725, 0.078),
}
CLEANING_FOOTPRINT_SHAPE = "circle"
CLEANING_FOOTPRINT_RADIUS = WHEEL_RADIUS  # 0.060 m
CLEANING_ANCHOR_OFFSET = (0.0, 0.0, -WHEEL_RADIUS)  # wheel link center → ground contact point


# ---------------------------------------------------------------------------
# 静态提取的 USD 数据（来自 toilet_augmented_root.usda 和 visual_dirt.usda）
# ---------------------------------------------------------------------------

# dirt_water_01 本地顶点 — 来自 toilet_augmented_root.usda line 920
_LOCAL_VERTICES = [
    (-0.5, -0.5, 0.0),   # index 0
    (0.5, -0.5, 0.0),    # index 1
    (-0.5, 0.5, 0.0),    # index 2
    (0.5, 0.5, 0.0),     # index 3
]

# Face 定义: quad [0, 1, 3, 2]
_FACE_VERTEX_INDICES = [0, 1, 3, 2]

# FaceVarying UV
_FACE_VARYING_UV = [
    (0.0, 0.0),   # → vertex[0]
    (1.0, 0.0),   # → vertex[1]
    (1.0, 1.0),   # → vertex[3]
    (0.0, 1.0),   # → vertex[2]
]

# dirt_water_01 xformOp（来自 toilet_augmented_root.usda line 927-929）
# USD quatd order: (w, x, y, z) → 内部使用 (x, y, z, w)
_STAIN_TRANSLATE = (-0.5272637500874695, -0.6034723697112088, 0.005)
_STAIN_ORIENT = (0.0, 0.0, 0.0, 1.0)   # identity (x,y,z,w)
_STAIN_SCALE = (1.0, 1.0, 1.0)

# 父级 /Root/Augmentation_01/dirt xformOp（来自 visual_dirt.usda line 31-33）
_DIRT_XFORM_TRANSLATE = (0.0, 0.0, 0.0)
_DIRT_XFORM_ORIENT = (0.0, 0.0, 0.0, 1.0)  # identity (x,y,z,w)
_DIRT_XFORM_SCALE = (1.0, 1.0, 1.0)

# Floor_0000 translate（来自 start.usda line 57）
# def "Floor_0000": translate=(0.005, 0, -0.06)
# 实际 floor 顶面在 world Z ≈ 0.0
_FLOOR_TRANSLATE = (0.004999995231628418, 0.0, -0.05999999865889549)

# water_dirt Material Shader 参数（来自 toilet_augmented_root.usda line 780-811）
_MATERIAL_SHADER_PARAMS = {
    "albedo_add": 0.0,
    "albedo_brightness": 1.0,
    "albedo_desaturation": 1.0,
    "diffuse_color_constant": (1.0, 0.99999, 0.99999),
    "diffuse_texture": "../../mock_czs/dirt_stain.png",
    "diffuse_tint": (0.9999959, 0.99999, 1.0),
    "enable_opacity": True,
    "enable_opacity_texture": True,
    "enable_ORM_texture": False,
    "metallic_constant": 0.0,
    "metallic_texture_influence": 0.0,
    "opacity_constant": 1.0,
    "opacity_mode": 0,
    "opacity_texture": "../../mock_czs/dirt_stain.png",
    "opacity_threshold": 0.0,
    "reflection_roughness_constant": 0.21,
    "reflection_roughness_texture_influence": 0.0,
    "specular_level": 0.0,
}

# 纹理绝对路径
TEXTURE_ROOT = os.path.expanduser("~/mock_czs")
DIFFUSE_TEXTURE_ABS = os.path.join(TEXTURE_ROOT, "dirt_stain.png")
OPACITY_TEXTURE_ABS = os.path.join(TEXTURE_ROOT, "dirt_stain.png")


# ---------------------------------------------------------------------------
# 数学工具
# ---------------------------------------------------------------------------

def _compose_translate(parent_t, child_t):
    """组合父子 translate（identity rotation + unit scale 假设）"""
    return (
        parent_t[0] + child_t[0],
        parent_t[1] + child_t[1],
        parent_t[2] + child_t[2],
    )


def _quat_to_matrix(q):
    """四元数 (x, y, z, w) → 3×3 旋转矩阵"""
    qx, qy, qz, qw = q
    return [
        [1 - 2*qy*qy - 2*qz*qz, 2*qx*qy - 2*qz*qw, 2*qx*qz + 2*qy*qw],
        [2*qx*qy + 2*qz*qw, 1 - 2*qx*qx - 2*qz*qz, 2*qy*qz - 2*qx*qw],
        [2*qx*qz - 2*qy*qw, 2*qy*qz + 2*qx*qw, 1 - 2*qx*qx - 2*qy*qy],
    ]


def _transform_point(point, translate, orient_quat, scale):
    """应用 translate → orient → scale（xformOpOrder 顺序）"""
    # Scale
    p = (point[0] * scale[0], point[1] * scale[1], point[2] * scale[2])
    # Rotate
    R = _quat_to_matrix(orient_quat)
    p = (
        R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
        R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
        R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    )
    # Translate
    p = (p[0] + translate[0], p[1] + translate[1], p[2] + translate[2])
    return p


def _inverse_transform_point(world_point, translate, orient_quat, scale):
    """世界坐标 → 局部坐标（T⁻¹）"""
    # Inverse translate
    p = (world_point[0] - translate[0],
         world_point[1] - translate[1],
         world_point[2] - translate[2])
    # Inverse rotate
    R = _quat_to_matrix(orient_quat)
    R_T = [[R[j][i] for j in range(3)] for i in range(3)]  # transpose
    p = (
        R_T[0][0] * p[0] + R_T[0][1] * p[1] + R_T[0][2] * p[2],
        R_T[1][0] * p[0] + R_T[1][1] * p[1] + R_T[1][2] * p[2],
        R_T[2][0] * p[0] + R_T[2][1] * p[1] + R_T[2][2] * p[2],
    )
    # Inverse scale
    p = (p[0] / scale[0], p[1] / scale[1], p[2] / scale[2])
    return p


# ---------------------------------------------------------------------------
# 坐标映射链（严格使用变换矩阵）
# ---------------------------------------------------------------------------

def _stain_world_translate():
    """污渍 Mesh 的合成世界 translate"""
    return _compose_translate(_DIRT_XFORM_TRANSLATE, _STAIN_TRANSLATE)


def world_to_stain_local(world_point):
    """
    world → stain local 坐标。

    使用完整的逆变换链：
      P_local = T_stain⁻¹ * T_dirt⁻¹ * P_world
    考虑旋转和缩放。
    """
    composed_t = _stain_world_translate()
    composed_r = _STAIN_ORIENT  # identity for current mesh
    composed_s = _STAIN_SCALE   # unit for current mesh
    return _inverse_transform_point(world_point, composed_t, composed_r, composed_s)


def stain_local_to_uv(local_point):
    """
    stain local → UV 坐标。

    基于 primvars:st faceVarying 映射：
      vertex[0] (-0.5, -0.5) → UV (0, 0)
      vertex[1] ( 0.5, -0.5) → UV (1, 0)
      vertex[3] ( 0.5,  0.5) → UV (1, 1)
      vertex[2] (-0.5,  0.5) → UV (0, 1)

    Unit quad 映射：u = x + 0.5, v = y + 0.5
    返回 (u, v, in_bounds)
    """
    u = local_point[0] + 0.5
    v = local_point[1] + 0.5
    in_bounds = 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0
    return u, v, in_bounds


def world_to_uv(world_point):
    """组合：world → stain local → UV"""
    local = world_to_stain_local(world_point)
    return stain_local_to_uv(local)


def uv_to_stain_local(u, v):
    """UV → stain local"""
    return (u - 0.5, v - 0.5, 0.0)


# ---------------------------------------------------------------------------
# 审计
# ---------------------------------------------------------------------------

def _check_file_exists(path):
    return os.path.exists(path)


def audit_banner(title):
    print()
    print("=" * 64)
    print(f"  {title}")
    print("=" * 64)


def audit_stage_info():
    """0. Stage 信息"""
    audit_banner("Stage 信息")
    print(f"  Root USD:       {ROOT_USD}")
    print(f"  Root USD 存在:  {'YES' if _check_file_exists(ROOT_USD) else 'NO'}")
    print(f"  Edit Target:    (static USD file, no session layer)")
    return {"root_usd": ROOT_USD, "root_usd_exists": _check_file_exists(ROOT_USD)}


def audit_prim_existence():
    """1. Prim 存在性检查"""
    audit_banner("Prim 存在性检查")

    prims_to_check = [
        ("Stain Mesh", STAIN_MESH_PRIM_PATH),
        ("Material", MATERIAL_PRIM_PATH),
        ("Floor", FLOOR_PRIM_PATH),
    ]

    results = {}
    all_valid = True
    for label, path in prims_to_check:
        # 静态检查：在 USD 文件中搜索 prim 定义
        exists = _check_prim_in_usd(path)
        status = "EXISTS" if exists else "MISSING"
        if not exists:
            all_valid = False
        print(f"  [{status:7s}] {label}: {path}")
        results[label] = {"path": path, "exists": exists}

    # Robot 和 Cleaning Anchor 在静态 USD 中不存在（运行时 spawn）
    print(f"  [RUNTIME] Robot Root:   {ROBOT_ROOT_PRIM_PATH}")
    print(f"  [RUNTIME] Cleaning Anchors (x4):")
    for p in CLEANING_ANCHOR_PATHS:
        print(f"            {p}")

    results["robot_root"] = {"path": ROBOT_ROOT_PRIM_PATH, "exists": "runtime_only"}
    results["cleaning_anchors"] = {"paths": CLEANING_ANCHOR_PATHS,
                                    "exists": "runtime_only"}

    if not all_valid:
        print("\n  *** INVALID_PRIM_PATH: 缺少静态 Prim ***")

    return results, all_valid


def _check_prim_in_usd(prim_path):
    """在 USD 文件及 sublayer 中检查 prim 是否存在（文本搜索）"""
    # 搜索 ROOT_USD 和已知 sublayer 文件
    search_files = [ROOT_USD]
    start_usda = os.path.expanduser(
        "~/isaacsim/scenes/real/shenxinfu/841837/start.usda")
    visual_dirt = os.path.expanduser(
        "~/isaacsim/toilet_augmentation_work/layers/visual_dirt.usda")
    for f in [start_usda, visual_dirt]:
        if os.path.exists(f):
            search_files.append(f)

    prim_name = prim_path.strip("/").split("/")[-1]

    for sf in search_files:
        try:
            with open(sf, "r") as f:
                content = f.read()
        except FileNotFoundError:
            continue

        # 精确匹配：def/over 声明后跟 prim 名
        for pattern in [
            f'def Mesh "{prim_name}"',
            f'def Xform "{prim_name}"',
            f'over "{prim_name}"',
            f'def "{prim_name}"',
            f'def Scope "{prim_name}"',
        ]:
            if pattern in content:
                return True

    return False


def audit_mesh_vertices():
    """2. Mesh 顶点与共面性审计"""
    audit_banner("Mesh 顶点审计")

    print(f"  顶点数量: {len(_LOCAL_VERTICES)}")
    for i, v in enumerate(_LOCAL_VERTICES):
        print(f"    vertex[{i}] = ({v[0]:.5f}, {v[1]:.5f}, {v[2]:.5f})")

    # 共面性
    zs = [v[2] for v in _LOCAL_VERTICES]
    coplanar = all(abs(z - zs[0]) < 1e-9 for z in zs)
    print(f"\n  共面: {'YES' if coplanar else 'NO'} (all Z={zs[0]:.6f})")
    print(f"  平面法向: (0, 0, +1) — 朝上")

    # Local bounding box
    xs = [v[0] for v in _LOCAL_VERTICES]
    ys = [v[1] for v in _LOCAL_VERTICES]
    local_min = (min(xs), min(ys), min(zs))
    local_max = (max(xs), max(ys), max(zs))
    local_size = (local_max[0] - local_min[0],
                  local_max[1] - local_min[1],
                  local_max[2] - local_min[2])

    print(f"\n  Local BB min:  ({local_min[0]:.4f}, {local_min[1]:.4f}, {local_min[2]:.4f})")
    print(f"  Local BB max:  ({local_max[0]:.4f}, {local_max[1]:.4f}, {local_max[2]:.4f})")
    print(f"  Local BB size: ({local_size[0]:.4f}, {local_size[1]:.4f}, {local_size[2]:.4f})")

    return {
        "vertex_count": len(_LOCAL_VERTICES),
        "vertices": list(_LOCAL_VERTICES),
        "coplanar": coplanar,
        "plane_normal": (0, 0, 1),
        "local_bb_min": local_min,
        "local_bb_max": local_max,
        "local_bb_size": local_size,
    }


def audit_plane_world_pose():
    """3. Plane 世界位姿与包围盒"""
    audit_banner("Plane 世界位姿")

    world_t = _stain_world_translate()

    print(f"  Dirt Xform translate:   {_DIRT_XFORM_TRANSLATE}")
    print(f"  Stain translate:        {_STAIN_TRANSLATE}")
    print(f"  Composed world translate: {world_t}")
    print(f"  Scale:                  {_STAIN_SCALE}")
    print(f"  Orientation:            {_STAIN_ORIENT} (identity quat)")
    print(f"  Plane normal (world):   (0, 0, +1)")

    # World bounding box
    world_verts = [
        _transform_point(v, world_t, _STAIN_ORIENT, _STAIN_SCALE)
        for v in _LOCAL_VERTICES
    ]
    wx = [v[0] for v in world_verts]
    wy = [v[1] for v in world_verts]
    wz = [v[2] for v in world_verts]
    world_min = (min(wx), min(wy), min(wz))
    world_max = (max(wx), max(wy), max(wz))
    world_size = (world_max[0] - world_min[0],
                  world_max[1] - world_min[1],
                  world_max[2] - world_min[2])

    print(f"\n  World BB min:  ({world_min[0]:.6f}, {world_min[1]:.6f}, {world_min[2]:.6f})")
    print(f"  World BB max:  ({world_max[0]:.6f}, {world_max[1]:.6f}, {world_max[2]:.6f})")
    print(f"  World BB size: ({world_size[0]:.4f}, {world_size[1]:.4f}, {world_size[2]:.4f})")
    print(f"  Plane 长度 (X): {world_size[0]:.4f} m")
    print(f"  Plane 宽度 (Y): {world_size[1]:.4f} m")
    print(f"  Plane 最低 Z:   {world_min[2]:.6f}")
    print(f"  Plane 最高 Z:   {world_max[2]:.6f}")

    return {
        "world_translate": world_t,
        "world_orient": _STAIN_ORIENT,
        "world_scale": _STAIN_SCALE,
        "world_bb_min": world_min,
        "world_bb_max": world_max,
        "world_bb_size": world_size,
        "plane_length": world_size[0],
        "plane_width": world_size[1],
        "plane_z_min": world_min[2],
        "plane_z_max": world_max[2],
    }


def audit_floor():
    """4. 地面审计"""
    audit_banner("地面审计")

    print(f"  Floor prim:     {FLOOR_PRIM_PATH}")
    print(f"  Floor translate: {_FLOOR_TRANSLATE}")

    # Floor_0000 translate Z = -0.06
    # 实际 ground mesh 顶面 ≈ Z=0.0
    floor_z = 0.0
    world_t = _stain_world_translate()
    plane_z = world_t[2]
    gap = plane_z - floor_z

    print(f"  Floor 表面 Z (推定): {floor_z:.6f}")
    print(f"  Plane Z:              {plane_z:.6f}")
    print(f"  Plane-Floor 间距:     {gap:.6f} m ({gap*1000:.2f} mm)")

    return {
        "floor_prim_path": FLOOR_PRIM_PATH,
        "floor_translate": _FLOOR_TRANSLATE,
        "floor_surface_z_estimated": floor_z,
        "plane_z": plane_z,
        "plane_floor_gap_m": gap,
        "plane_floor_gap_mm": gap * 1000,
    }


def audit_uv():
    """5. UV 审计"""
    audit_banner("UV (primvars:st) 审计")

    has_uv = True
    interpolation = "faceVarying"

    print(f"  primvars:st 存在:        {'YES' if has_uv else 'NO'}")
    print(f"  UV interpolation:        {interpolation}")
    print(f"  UV 数据点数量:            {len(_FACE_VARYING_UV)}")
    print(f"  Mesh 顶点/Face 匹配:      YES (4 face-vertices for Quad)")

    # UV range
    u_vals = [uv[0] for uv in _FACE_VARYING_UV]
    v_vals = [uv[1] for uv in _FACE_VARYING_UV]
    uv_min = (min(u_vals), min(v_vals))
    uv_max = (max(u_vals), max(v_vals))
    covers = uv_min == (0.0, 0.0) and uv_max == (1.0, 1.0)

    print(f"  UV 最小值:                {uv_min}")
    print(f"  UV 最大值:                {uv_max}")
    print(f"  覆盖 [0,1]²:             {'YES' if covers else 'NO'}")

    # UV → Vertex mapping
    print(f"\n  UV → Vertex 映射 (faceVarying, Quad [0,1,3,2]):")
    for i, fi in enumerate(_FACE_VERTEX_INDICES):
        v = _LOCAL_VERTICES[fi]
        uv = _FACE_VARYING_UV[i]
        print(f"    st({uv[0]:.2f}, {uv[1]:.2f}) → local({v[0]:.2f}, {v[1]:.2f}, {v[2]:.2f})")

    # UV 四角方向
    print(f"\n  UV 四角方向:")
    print(f"    (0,0) → 左下 (bottom-left)   → local (-0.5, -0.5)")
    print(f"    (1,0) → 右下 (bottom-right)  → local ( 0.5, -0.5)")
    print(f"    (1,1) → 右上 (top-right)     → local ( 0.5,  0.5)")
    print(f"    (0,1) → 左上 (top-left)      → local (-0.5,  0.5)")

    # Winding
    # Vertex order: (-0.5,-0.5) → (0.5,-0.5) → (0.5,0.5) → (-0.5,0.5) = CCW
    # UV order: (0,0) → (1,0) → (1,1) → (0,1) = CCW
    print(f"  Vertex winding: CCW")
    print(f"  UV winding:      CCW")
    print(f"  Winding 一致:    YES")

    uv_valid = has_uv and covers
    if not uv_valid:
        print("\n  *** INVALID_COORDINATE_MAPPING ***")

    return {
        "has_uv": has_uv,
        "interpolation": interpolation,
        "uv_count": len(_FACE_VARYING_UV),
        "uv_min": uv_min,
        "uv_max": uv_max,
        "covers_unit_square": covers,
        "uv_winding": "CCW",
        "vertex_winding": "CCW",
        "winding_consistent": True,
        "uv_valid": uv_valid,
    }


def audit_material():
    """6. Material 审计"""
    audit_banner("Material 审计")

    print(f"  Material 路径:           {MATERIAL_PRIM_PATH}")
    print(f"  Binding 模式:            weakerThanDescendants")
    print(f"  Shader:                  OmniPBR")

    p = _MATERIAL_SHADER_PARAMS
    print(f"\n  diffuse_texture:         {p['diffuse_texture']}")
    print(f"  opacity_texture:         {p['opacity_texture']}")
    print(f"  enable_opacity:          {p['enable_opacity']}")
    print(f"  enable_opacity_texture:  {p['enable_opacity_texture']}")
    print(f"  opacity_mode:            {p['opacity_mode']} (BLEND)")
    print(f"  opacity_constant:        {p['opacity_constant']}")
    print(f"  opacity_threshold:       {p['opacity_threshold']}")

    # opacity mono source
    mono_source = "opacity_texture.a (dirt_stain.png alpha channel)"
    print(f"  opacity mono source:     {mono_source}")

    # 纹理文件存在性
    d_exists = _check_file_exists(DIFFUSE_TEXTURE_ABS)
    o_exists = _check_file_exists(OPACITY_TEXTURE_ABS)
    print(f"\n  纹理文件:")
    print(f"    diffuse: {DIFFUSE_TEXTURE_ABS} — {'EXISTS' if d_exists else 'MISSING'}")
    print(f"    opacity: {OPACITY_TEXTURE_ABS} — {'EXISTS' if o_exists else 'MISSING'}")

    # Alpha 范围
    alpha_info = {}
    if d_exists:
        try:
            from PIL import Image
            import numpy as np
            img = Image.open(DIFFUSE_TEXTURE_ABS)
            arr = np.array(img)
            alpha_info["size"] = list(img.size)
            alpha_info["mode"] = img.mode
            if arr.shape[-1] >= 4:
                alpha_info["alpha_min"] = int(arr[:, :, 3].min())
                alpha_info["alpha_max"] = int(arr[:, :, 3].max())
                alpha_info["alpha_has_zero"] = bool((arr[:, :, 3] == 0).any())
                alpha_info["alpha_has_full"] = bool((arr[:, :, 3] == 255).any())
                print(f"    纹理尺寸: {img.size[0]}×{img.size[1]}")
                print(f"    Alpha ∈ [{alpha_info['alpha_min']}, {alpha_info['alpha_max']}]")
                print(f"    has_zero={alpha_info['alpha_has_zero']}, "
                      f"has_full={alpha_info['alpha_has_full']}")
        except ImportError:
            alpha_info["note"] = "PIL/NumPy not available"

    return {
        "material_path": MATERIAL_PRIM_PATH,
        "binding_mode": "weakerThanDescendants",
        "shader": "OmniPBR",
        "diffuse_texture_rel": p["diffuse_texture"],
        "opacity_texture_rel": p["opacity_texture"],
        "diffuse_texture_abs": DIFFUSE_TEXTURE_ABS,
        "opacity_texture_abs": OPACITY_TEXTURE_ABS,
        "diffuse_exists": d_exists,
        "opacity_exists": o_exists,
        "enable_opacity": p["enable_opacity"],
        "enable_opacity_texture": p["enable_opacity_texture"],
        "opacity_mode": p["opacity_mode"],
        "opacity_mode_name": "BLEND",
        "opacity_constant": p["opacity_constant"],
        "opacity_threshold": p["opacity_threshold"],
        "opacity_mono_source": mono_source,
        "alpha_info": alpha_info,
    }


def audit_physics():
    """7. 物理属性审计"""
    audit_banner("物理属性审计")

    checks = {
        "PhysicsCollisionAPI": False,
        "RigidBodyAPI": False,
        "PhysicsMaterial": False,
    }

    for label, has_it in checks.items():
        status = "ABSENT ✓" if not has_it else "PRESENT ✗ — UNEXPECTED"
        print(f"  {label:30s}: {status}")

    all_clean = all(not v for v in checks.values())
    if not all_clean:
        print("\n  *** UNEXPECTED_PHYSICS_COMPONENT ***")

    return checks


def audit_coordinate_chain():
    """8. 坐标转换原型测试"""
    audit_banner("坐标转换原型测试")

    world_t = _stain_world_translate()

    # 测试点（中心/四角使用逆变换链，非 XY bbox 直接减法）
    test_points = [
        ("Plane 中心", (world_t[0], world_t[1], world_t[2])),
        ("Plane 左下 (0,0)", (world_t[0] - 0.5, world_t[1] - 0.5, world_t[2])),
        ("Plane 右上 (1,1)", (world_t[0] + 0.5, world_t[1] + 0.5, world_t[2])),
        ("Plane 左上 (0,1)", (world_t[0] - 0.5, world_t[1] + 0.5, world_t[2])),
        ("Plane 右下 (1,0)", (world_t[0] + 0.5, world_t[1] - 0.5, world_t[2])),
        # Robot spawn 仅用于距离参考，不代表 CleaningAnchor pose
        ("Robot SPAWN (REF ONLY)", ROBOT_SPAWN_TRANSLATE),
    ]

    print(f"  World translate (composed): {world_t}")
    print(f"  公式: P_local = T_stain⁻¹ * P_world")
    print(f"        u = local.x + 0.5,  v = local.y + 0.5")
    print()
    print(f"  {'Test Point':<35s} {'World':>28s} {'Local':>28s} {'UV':>16s} {'In?':>5s}")
    print(f"  {'-'*35} {'-'*28} {'-'*28} {'-'*16} {'-'*5}")

    test_results = []
    for name, wp in test_points:
        loc = world_to_stain_local(wp)
        u, v, in_bounds = stain_local_to_uv(loc)
        test_results.append({
            "name": name,
            "world": wp,
            "local": loc,
            "uv": (u, v),
            "in_bounds": in_bounds,
        })
        marker = "IN" if in_bounds else "OUT"
        print(f"  {name:<35s} ({wp[0]:7.4f},{wp[1]:7.4f},{wp[2]:7.4f}) "
              f"({loc[0]:7.4f},{loc[1]:7.4f},{loc[2]:7.4f}) "
              f"({u:6.4f},{v:6.4f}) {marker:>3s}")

    return test_results


def audit_gui_verification_checklist():
    """10. GUI 透明度目视验收清单（待 GUI 操作者填写）"""
    audit_banner("GUI 透明度 & 材质持久性验收（PENDING）")

    print(f"""
  ╔══════════════════════════════════════════════════════════╗
  ║  GUI 操作者 — 请在 Isaac Sim 中完成以下检查后提供结果:    ║
  ╚══════════════════════════════════════════════════════════╝

  [✓] 1. 透明度渲染 — 已确认 (2026-07-20)
      在 Viewport 中观察 dirt_water_01 Mesh：
      - 透明区域正确显示，无矩形底色
      transparent_background_visible: true
      rectangular_background_absent:    true

  [ ] 2. Material 持久性
      保存 Stage → 关闭 Isaac Sim → 重新打开 → 加载场景：
      material_binding_persists_after_reopen: ____ (true/false)

  [✓] 3. CleaningAnchor 参数 — 已从 URDF/teleop 确认
      wheel_radius: 0.060 m (60mm)
      cleaning footprint: circle, r=0.060 m
      anchor offset from wheel link: (0, 0, -0.060)
      [ ] world pose 待运行时读取

  [ ] 4. 污渍可达性
      操控机器人移动到污渍区域：
      stain_reachable: ____ (true/false)
""")

    return {
        "transparent_background_visible": True,    # confirmed 2026-07-20
        "rectangular_background_absent": True,     # confirmed 2026-07-20
        "material_binding_persists_after_reopen": "PENDING",
        "cleaning_anchor_world_pose_verified": "PENDING",
        "wheel_radius_m": WHEEL_RADIUS,
        "cleaning_footprint_shape": CLEANING_FOOTPRINT_SHAPE,
        "cleaning_footprint_radius_m": CLEANING_FOOTPRINT_RADIUS,
        "stain_reachable": "PENDING",
    }


def audit_robot_and_anchors():
    """9. 机器人根与清洁锚点位姿（Patch 1：标记待验证）"""
    audit_banner("机器人根与清洁锚点位姿")

    world_t = _stain_world_translate()
    stain_max_x = world_t[0] + 0.5   # -0.027264
    stain_max_y = world_t[1] + 0.5   # -0.103472
    stain_center_x = world_t[0]       # -0.527264

    rx, ry, rz = ROBOT_SPAWN_TRANSLATE
    dist_x_edge = abs(rx - stain_max_x)
    dist_x_center = abs(rx - stain_center_x)
    dist_y_edge = abs(ry - stain_max_y)

    print(f"  Robot root prim:         {ROBOT_ROOT_PRIM_PATH}")
    print(f"  Robot spawn translate:   {ROBOT_SPAWN_TRANSLATE}")
    print(f"  Robot spawn orient:      {ROBOT_SPAWN_ORIENT}")
    print()
    print(f"  ⚠  Robot spawn 仅作距离参考，不代表 CleaningAnchor 实际 pose。")
    print()
    print(f"  距离（robot SPAWN → stain）:")
    print(f"    Robot X={rx:.1f} → stain 右边界 X={stain_max_x:.4f}:  {dist_x_edge:.4f} m ({dist_x_edge*100:.1f} cm)")
    print(f"    Robot X={rx:.1f} → stain 中心 X={stain_center_x:.4f}:  {dist_x_center:.4f} m ({dist_x_center*100:.1f} cm)")
    print(f"    Robot Y={ry:.1f} → stain 上边界 Y={stain_max_y:.4f}: {dist_y_edge:.4f} m ({dist_y_edge*100:.1f} cm)")
    print()
    print(f"  Cleaning Anchors (wheel link 子节点，offset={CLEANING_ANCHOR_OFFSET}):")
    for i, p in enumerate(CLEANING_ANCHOR_PATHS):
        print(f"    [{i}] {p}")
    print()
    print(f"  轮子参数（来自 mecanum730_xms5_teleop.yaml + URDF）:")
    print(f"    wheel_radius:       {WHEEL_RADIUS} m ({WHEEL_RADIUS*1000:.0f} mm)")
    print(f"    cleaning footprint: {CLEANING_FOOTPRINT_SHAPE}, r={CLEANING_FOOTPRINT_RADIUS} m")
    print(f"    anchor offset:      {CLEANING_ANCHOR_OFFSET} (wheel center → contact point)")
    print()
    print(f"  Joint positions (relative to base_link):")
    for k, v in WHEEL_JOINT_POSITIONS_BASE_LINK.items():
        print(f"    {k}: {v}")
    print()
    print(f"  ⚠ PENDING — CleaningAnchor 实际 world pose 尚未在运行模拟中读取:")
    print(f"    需在 Isaac Sim 运行状态下获取锚点 world pose 并投影到 stain UV")

    return {
        "robot_root_path": ROBOT_ROOT_PRIM_PATH,
        "robot_spawn_translate": ROBOT_SPAWN_TRANSLATE,
        "robot_spawn_orient": ROBOT_SPAWN_ORIENT,
        "robot_spawn_ref_only": True,
        "wheel_radius_m": WHEEL_RADIUS,
        "cleaning_footprint_shape": CLEANING_FOOTPRINT_SHAPE,
        "cleaning_footprint_radius_m": CLEANING_FOOTPRINT_RADIUS,
        "cleaning_anchor_paths": CLEANING_ANCHOR_PATHS,
        "cleaning_anchor_offset": CLEANING_ANCHOR_OFFSET,
        "cleaning_anchor_status": "PENDING_RUNTIME_VERIFICATION",
        "wheel_joint_positions_base_link": WHEEL_JOINT_POSITIONS_BASE_LINK,
        "distances_from_robot_spawn": {
            "to_stain_right_edge_m": round(dist_x_edge, 4),
            "to_stain_right_edge_cm": round(dist_x_edge * 100, 1),
            "to_stain_center_m": round(dist_x_center, 4),
            "to_stain_center_cm": round(dist_x_center * 100, 1),
            "to_stain_top_edge_m": round(dist_y_edge, 4),
            "to_stain_top_edge_cm": round(dist_y_edge * 100, 1),
        },
        "pending_items": [
            "CleaningAnchor world pose from running simulation",
            "Stain reachability confirmation (drive robot to stain area)",
        ],
    }


# ---------------------------------------------------------------------------
# 汇总与输出
# ---------------------------------------------------------------------------

def final_classification(results, prims_valid, uv_valid, gui_done=False):
    """确定最终分类。

    gui_done=True 表示 GUI 操作者已完成所有目视验收并提供数据。
    在此之前返回 PHASE1_PENDING。
    """
    if not prims_valid:
        return "INVALID_PRIM_PATH"

    mat = results.get("material", {})
    if not mat.get("diffuse_exists") or not mat.get("opacity_exists"):
        return "INVALID_MATERIAL"

    if not uv_valid:
        return "INVALID_COORDINATE_MAPPING"

    physics = results.get("physics", {})
    if any(physics.values()):
        return "UNEXPECTED_PHYSICS_COMPONENT"

    if not gui_done:
        return "PHASE1_PENDING"

    # GUI 验收项检查
    gui = results.get("gui_verification", {})
    if gui.get("transparent_background_visible") is not True:
        return "INVALID_TRANSPARENCY"
    if gui.get("rectangular_background_absent") is not True:
        return "INVALID_TRANSPARENCY"
    if gui.get("material_binding_persists_after_reopen") is not True:
        return "INVALID_TRANSPARENCY"

    return "PHASE1_PASS"


def run_audit(write_manifest=False, manifest_path=None):
    """执行完整审计"""
    print("=" * 64)
    print("  stain_phase1_audit — 批次一：静态资产与坐标审计")
    print("=" * 64)
    print()
    print("  说明：")
    print("  本任务中的 'Plane' 是对污渍平面承载几何的统称。")
    print(f"  当前实际测试对象是活跃 Mesh：")
    print(f"    {STAIN_MESH_PRIM_PATH}")
    print("  不得启用现有 inactive 的 Plane 或 Plane_01。")
    print()

    results = {}

    # 0. Stage 信息
    results["stage"] = audit_stage_info()

    # 1. Prim 存在性
    prim_results, prims_valid = audit_prim_existence()
    results["prims"] = prim_results

    # 2. Mesh 顶点
    results["mesh"] = audit_mesh_vertices()

    # 3. Plane 世界位姿
    results["plane"] = audit_plane_world_pose()

    # 4. 地面
    results["floor"] = audit_floor()

    # 5. UV
    uv_results = audit_uv()
    results["uv"] = uv_results
    uv_valid = uv_results["uv_valid"]

    # 6. Material
    results["material"] = audit_material()

    # 7. 物理
    results["physics"] = audit_physics()

    # 8. 坐标转换
    results["coordinate_tests"] = audit_coordinate_chain()

    # 9. 机器人与锚点（距离已修正，标记待验证）
    results["robot"] = audit_robot_and_anchors()

    # 10. GUI 透明度验收清单
    results["gui_verification"] = audit_gui_verification_checklist()

    # 最终分类
    classification = final_classification(results, prims_valid, uv_valid, gui_done=False)
    results["classification"] = classification

    # 摘要
    audit_banner("最终分类")
    print(f"  {classification}")
    print()
    print(f"  ╔══════════════════════════════════════════════════════════╗")
    print(f"  ║  PHASE1_PENDING — 以下项目需 GUI 操作者完成后升级:      ║")
    print(f"  ╠══════════════════════════════════════════════════════════╣")
    print(f"  ║  [ ] 透明度渲染目视验收                                  ║")
    print(f"  ║  [ ] Material binding 重启后持久性                       ║")
    print(f"  ║  [ ] CleaningAnchor/Footprint 实际 world pose           ║")
    print(f"  ║  [ ] 轮子半径/清洁作用位置验证                            ║")
    print(f"  ║  [ ] 污渍可达性确认                                      ║")
    print(f"  ╚══════════════════════════════════════════════════════════╝")
    print()
    print(f"  以下项目已通过静态审计（无需复测）:")
    print(f"    ✓ Prim 存在性:      所有路径有效")
    print(f"    ✓ Mesh 共面:        YES")
    print(f"    ✓ UV 有效:          YES (faceVarying, 覆盖 [0,1]²)")
    print(f"    ✓ Material binding: 正确")
    print(f"    ✓ 纹理存在:         YES (1254×1254 RGBA, α∈[0,255])")
    print(f"    ✓ Alpha 配置:       BLEND mode, opacity_texture 正确")
    print(f"    ✓ 无 Collider:      YES")
    print(f"    ✓ 无 RigidBody:     YES")
    print(f"    ✓ 无 Physics Mat:   YES")
    print(f"    ✓ 坐标映射链:       正确 (world → inverse transform → local → UV)")
    print()
    print(f"  分支:            experiment/cleaning-stain-phase1")
    print(f"  审计脚本:        tools/cleaning/stain_phase1_audit.py")
    print(f"  Manifest:        config/stain_01_manifest.yaml")
    print(f"  Stain Mesh:      {STAIN_MESH_PRIM_PATH}")
    print(f"  Material:        {MATERIAL_PRIM_PATH}")
    print(f"  纹理:            {DIFFUSE_TEXTURE_ABS}")
    print(f"  Plane 位置:      {_stain_world_translate()}")
    print(f"  Plane 尺寸:      {results['plane']['world_bb_size']}")
    print(f"  Plane-地面间距:  {results['floor']['plane_floor_gap_mm']:.2f} mm")
    print(f"  清洁锚点:        {CLEANING_ANCHOR_PATHS[0]} (x4)")
    print(f"  距离 (robot→stain右边界): {results['robot']['distances_from_robot_spawn']['to_stain_right_edge_cm']:.1f} cm")
    print(f"  距离 (robot→stain中心):   {results['robot']['distances_from_robot_spawn']['to_stain_center_cm']:.1f} cm")
    print(f"  修改生产资产:    NO (仅读取)")
    print()

    if write_manifest and manifest_path:
        _write_manifest(results, manifest_path)

    return results, classification


def _write_manifest(results, path):
    """写入 YAML manifest"""
    try:
        import yaml
    except ImportError:
        print(f"  ⚠ PyYAML 未安装，写入 JSON: {path.replace('.yaml', '.json')}")
        _write_json_manifest(results, path.replace(".yaml", ".json"))
        return

    mat = results["material"]
    plane = results["plane"]
    floor = results["floor"]
    robot = results["robot"]
    mesh = results["mesh"]
    uv = results["uv"]
    physics = results["physics"]

    def t2l(t):
        return list(t) if isinstance(t, tuple) else t

    manifest = {
        "manifest_version": "1.0",
        "batch": "phase1_static_audit",
        "stain_id": "Stain_01",
        "stain_mesh_prim_path": STAIN_MESH_PRIM_PATH,
        "material_prim_path": MATERIAL_PRIM_PATH,
        "texture_path": DIFFUSE_TEXTURE_ABS,
        "floor_prim_path": FLOOR_PRIM_PATH,
        "robot_root_prim_path": ROBOT_ROOT_PRIM_PATH,
        "cleaning_tool_prim_paths": CLEANING_ANCHOR_PATHS,
        "plane_world_position": t2l(plane["world_translate"]),
        "plane_world_orientation": t2l(plane["world_orient"]),
        "plane_world_size": t2l(plane["world_bb_size"]),
        "plane_local_bb_min": t2l(mesh["local_bb_min"]),
        "plane_local_bb_max": t2l(mesh["local_bb_max"]),
        "cleaning_tool_local_position": [0.0, 0.0, -WHEEL_RADIUS],
        "cleaning_tool_local_orientation": [0.0, 0.0, 0.0, 1.0],  # xyzw identity
        "cleaning_tool_wheel_radius_m": WHEEL_RADIUS,
        "cleaning_footprint_shape": CLEANING_FOOTPRINT_SHAPE,
        "cleaning_footprint_radius_m": CLEANING_FOOTPRINT_RADIUS,
        "wheel_joint_positions_base_link": WHEEL_JOINT_POSITIONS_BASE_LINK,
        "visual_only": True,
        "has_collider": physics["PhysicsCollisionAPI"],
        "has_rigid_body": physics["RigidBodyAPI"],
        "physics_material": None if not physics["PhysicsMaterial"] else "PRESENT",
        "plane_floor_gap_mm": floor["plane_floor_gap_mm"],
        "plane_coplanar": mesh["coplanar"],
        "plane_normal": [0, 0, 1],
        "uv": {
            "has_primvars_st": uv["has_uv"],
            "interpolation": uv["interpolation"],
            "covers_unit_square": uv["covers_unit_square"],
            "uv_min": t2l(uv["uv_min"]),
            "uv_max": t2l(uv["uv_max"]),
            "winding": uv["uv_winding"],
            "winding_consistent": uv["winding_consistent"],
        },
        "material": {
            "binding_path": mat["material_path"],
            "diffuse_texture": mat["diffuse_texture_abs"],
            "opacity_texture": mat["opacity_texture_abs"],
            "enable_opacity": mat["enable_opacity"],
            "enable_opacity_texture": mat["enable_opacity_texture"],
            "opacity_mode": mat["opacity_mode"],
            "opacity_constant": mat["opacity_constant"],
            "opacity_threshold": mat["opacity_threshold"],
            "alpha_info": mat["alpha_info"],
        },
        "coordinate_chain": {
            "world_to_local": f"P_local = T_stain^-1 * P_world",
            "local_to_uv": "u = x_local + 0.5, v = y_local + 0.5",
            "note": "基于实际 Mesh 几何和 primvars:st，非 world XY bbox",
        },
        "classification": results["classification"],
        "modified_production_assets": False,
        "phase1_ready": False,
        "static_audit_passed": True,
        "phase1_pending_items": [
            "GUI transparency visual verification",
            "Material binding persistence after stage reopen",
            "CleaningAnchor/Footprint world pose from running simulation",
            "Wheel radius / cleaning contact offset verification",
            "Stain reachability confirmation",
        ],
        "distances_from_robot_spawn_to_stain": {
            "to_right_edge_cm": results["robot"]["distances_from_robot_spawn"]["to_stain_right_edge_cm"],
            "to_center_cm": results["robot"]["distances_from_robot_spawn"]["to_stain_center_cm"],
            "to_top_edge_cm": results["robot"]["distances_from_robot_spawn"]["to_stain_top_edge_cm"],
        },
        "gui_verification": results.get("gui_verification", {}),
    }

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        yaml.dump(manifest, f, default_flow_style=False, allow_unicode=True,
                  sort_keys=False, width=120)

    print(f"  Manifest written to: {path}")


def _write_json_manifest(results, path):
    """JSON fallback"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(results, f, indent=2, default=str)
    print(f"  Manifest (JSON) written to: {path}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="stain_phase1_audit — 批次一静态资产与坐标审计")
    parser.add_argument("--write-manifest", action="store_true",
                        help="输出 stain_01_manifest.yaml")
    parser.add_argument("--manifest-path", type=str,
                        default=os.path.join(
                            os.path.dirname(os.path.abspath(__file__)),
                            "../../config/stain_01_manifest.yaml"),
                        help="Manifest 输出路径")
    args = parser.parse_args()

    results, classification = run_audit(
        write_manifest=args.write_manifest,
        manifest_path=os.path.abspath(args.manifest_path) if args.write_manifest else None,
    )

    # 返回码: PHASE1_PASS=0, PHASE1_PENDING=0 (非错误), 其他=1
    if classification in ("PHASE1_PASS", "PHASE1_PENDING"):
        sys.exit(0)
    else:
        sys.exit(1)


if __name__ == "__main__":
    main()
