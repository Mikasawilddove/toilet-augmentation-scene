# toilet-augmentation-scene

厕所增强场景 — Isaac Sim 4.5.0 机器人仿真和污渍清洁。

## 场景结构

```
toilet_augmentation_work/
├── toilet_augmented_root.usda    # 根场景
├── layers/
│   ├── collision_fix.usda        # 门框碰撞修复
│   ├── visual_dirt.usda          # 污渍资产
│   ├── clutter.usda              # 杂物
│   ├── surface_physics.usda      # 表面物理
│   ├── lighting.usda             # 光照
│   ├── overrides.usda            # 材质覆盖
│   └── metadata.usda             # 元数据
├── dirt_sim/                     # 污渍清洁仿真
│   ├── tools/cleaning/
│   ├── config/
│   └── layers/
└── README.md
```

## 启动

```bash
ros2 service call /isaac/import_usd isaacsim_msgs/srv/ImportUsd \
  "{name: 'toilet', model: '', usd_path: '/home/stardust/isaacsim/toilet_augmentation_work/toilet_augmented_root.usda', control: false, ...}"
```

## 相关仓库

- 主代码: `github.com/Mikasawilddove/arena-isaac`
- 机器人资产: `github.com/Mikasawilddove/mecanum730-xms5-collision-assets`
