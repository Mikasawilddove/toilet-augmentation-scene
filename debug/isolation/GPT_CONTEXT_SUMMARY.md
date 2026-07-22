# GPT Context Summary — 2026-07-22

## 当前环境

- Isaac Sim 4.5.0, ROS 2 Humble, Ubuntu 22.04
- 三个 GitHub 仓库，分支和 README 已推送

## 已完成成果

### 1. Cleaning Stain Phase 1 — 静态资产审计 ✅
- 污渍 Mesh `dirt_water_01` 的顶点、UV、Material、纹理全部验证
- 坐标映射链：world → inverse stain transform → local → UV 验证通过
- 透明度三项验收全部 true（transparent_background_visible, rectangular_background_absent, material_binding_persists_after_reopen）
- 分类：PHASE1_PASS
- Wheel 参数：radius=0.060m, footprint=circle r=0.060m

### 2. 键盘控制修复 ✅
- **根因1**：6个残留 TRANSIENT_LOCAL publisher（7月19日 ros2cli 进程，20Hz 发 vx=0.012）淹没键盘输入
- **根因2**：Kinematic Collision Guard 默认 true，阻挡机器人移动
- **修复**：杀掉残留 publisher + `ARENA_ISAAC_ENABLE_KINEMATIC_COLLISION_GUARD=false`
- **启动命令格式**：Agent 端需用 `bash --norc --noprofile -c` 隔离 zsh 环境泄漏
- 已记录到 CLAUDE.md（Bug #8-#11）

### 3. Cleaning Brush Runtime Gate ✅
- 确认机器人资产中不存在独立刷轮 prim（只有 4 个麦轮 wheel_*_link）
- 创建虚拟 CleaningBrushAnchor（Xform，无 Mesh/Collider），父节点为 wheel link
- 刷轮参数（SIMULATED_PROXY，非实测）：radius=0.040m, footprint=矩形 0.080m×0.050m, Y offset=±0.090, Z offset=-0.020
- 四刷轮全部进入 3 个污渍（dirt_water_01, ink_water, clean_water）
- 分类：BRUSH_STAIN_REACHABLE

### 4. Cleaning Phase 2 — 纹理管道验证 ✅
- **发现**：`inputs:opacity_constant` 在 `enable_opacity_texture=true` 时无效（GUI 不变淡）
- **替代方案**：生成运行时 RGBA PNG → 缩放 Alpha 通道 → 替换 `inputs:opacity_texture`
- `_RuntimeOpacityTexture` 类：读取 dirt_stain.png → 缩放 alpha → A/B 双纹理交替写入 `/tmp/isaac_cleaning_phase2/` → `Sdf.AssetPath` swap
- **强制测试通过**：opacity=0.3 时 GUI 污渍明显变淡
- Material binding 修复：使用 `simulation_app.context` + `UsdShade.MaterialBindingAPI.ComputeBoundMaterial()`
- 在 `Usd.EditContext(stage, sessionLayer)` 中写入
- 已提交到 `feat/mecanum-force-slip-model` 分支

### 5. Senior PhysX Drive Integration Gate — 预检
- 候选人提交：98247b4（hundredthtree-OvO/arena-isaac, physx 分支）
- 独立 clone + 构建（`~/resources/arena_ws_physx_gate`, `install_physx_gate`）
- 架构审计：physx_diff_contact 无持续 root pose 写入，分类 FORCE_MODEL_DIFFERENTIAL
- 候选 robot spawn 失败：SdfPath trailing slash bug (`/World/robots/x/`)
- 分类：STARTUP_FAILED

## 当前阻塞问题

### A. Isaac Sim 崩溃（~50% 概率）⚠️ 最严重阻塞
- **模式**：场景加载稳定（ret=True），机器人 spawn 期间崩溃（"waiting for service to become available..."）
- **位置**：toilet_augmented_root.usda 的 sublayer 组合方式加载时
- **规律**：原始 start.usda 单独 import 稳定，toilet_augmented_root.usda 全部 sublayer 组合约 50% 概率崩溃
- **日志特征**：无 Python traceback，进程直接退出，或 "Simulation App Shutting Down"
- CLAUDE.md 已有记录但未根治

### B. Odom Proxy 触发未完成
- Texture 管道已验证 ✅
- Overlap 检测（wheel link ComputeLocalToWorldTransform）失败
- 需要 odom 代理：订阅 `/odom` → 机器人位置 → 判断是否在污渍区域 → 触发 contact_active
- Odom 代码曾编写但 git commit 失败导致丢失

### C. 刷轮 Footprint 重叠未修复
- `ComputeLocalToWorldTransform` 在 physx_wheels 模式下返回错误的 wheel link 位置
- 轮换为 odom 代理方案（待实现）

## 代码位置
- 主文件：`run_isaacsim.py`（`_StainOpacityBinding`, `_RuntimeOpacityTexture`, `_CleaningPhase2Controller`）
- 纹理管道：在 `_init()` 中创建 `_RuntimeOpacityTexture`，在 `_write_opacity()` 中更新
- Force test：曾临时在 `_init()` 后调用 `self._write_opacity(0.3)` 验证纹理管道（已移除）

## 当前分支状态
- `feat/mecanum-force-slip-model`：所有可工作代码（纹理管道、Material binding、键盘修复）
- 最新提交：`ff5b103` (README 更新)
