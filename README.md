# toilet-augmentation-scene

厕所增强场景 — 用于 Isaac Sim 4.5.0 的机器人仿真和污渍清洁视觉交互。

## 场景结构

```
toilet_augmentation_work/
├── toilet_augmented_root.usda    # 根场景（sublayer 组合）
├── layers/
│   ├── collision_fix.usda        # 门框碰撞修复（Box collider 替代 convexHull）
│   ├── visual_dirt.usda          # 污渍资产（dirt_water_01 等）
│   ├── clutter.usda              # 杂物（纸箱、锥桶、告示牌等）
│   ├── surface_physics.usda      # 表面物理覆盖层
│   ├── lighting.usda             # 光照配置
│   ├── overrides.usda            # 材质覆盖
│   └── metadata.usda             # 元数据
├── dirt_sim/                     # 污渍清洁仿真
│   ├── tools/cleaning/
│   │   ├── stain_phase1_audit.py     # Phase 1 静态审计脚本
│   │   └── cleaning_manager_phase2.py # Phase 2 清洁管理器
│   ├── config/
│   │   ├── stain_01_manifest.yaml    # 污渍清单
│   │   └── cleaning_phase2_opacity.yaml # 清洁配置
│   └── layers/
│       ├── cleaning_anchors.usda         # 旧版 Anchor（历史记录）
│       └── cleaning_brush_anchors.usda   # 新版刷轮 Anchor
└── README.md
```

## 污渍资产

| 污渍 | 路径 | Material | 纹理 |
|------|------|----------|------|
| dirt_water_01 | `/Root/Augmentation_01/dirt/dirt_water_01` | `water_dirt` | `dirt_stain.png` |
| ink_water | `/Root/Augmentation_01/dirt/ink_water` | `water_ink` | `dirt_stain.png` |
| clean_water | `/Root/Augmentation_01/dirt/clean_water` | `water_clean` | `clean_water.png` |
| oil_dirt | `/Root/Augmentation_01/dirt/oil_dirt` | `oil` | `oil_dirt.png` |
| water_dirt | `/Root/Augmentation_01/dirt/water_dirt` | `water` | `water_dirt.png` |

## Cleaning Anchor 参数

刷轮 Anchor 位于四个麦轮外侧：

| 参数 | 值 |
|------|-----|
| brush_radius | 0.040 m |
| brush_width | 0.050 m |
| Footprint | 矩形 0.080m × 0.050m |
| Y offset | ±0.090 m |
| Z offset | -0.020 m |

数据来源：`SIMULATED_PROXY`（基于轮子几何推导，非实测）

## 清洁验证状态

| Phase | 状态 |
|-------|------|
| Phase 1 静态审计 | ✅ PHASE1_PASS |
| 透明度验收 | ✅ true / true / true |
| 刷轮可达性 | ✅ 3/3 污渍触达 |
| Phase 2 纹理管道 | ✅ 运行时 Alpha 纹理生成验证 |
| Phase 2 端到端 | 🔄 开发中（odom 代理触发） |

## 相关仓库

- 主代码：`github.com/Mikasawilddove/arena-isaac`
- 机器人资产：`github.com/Mikasawilddove/mecanum730-xms5-collision-assets`
