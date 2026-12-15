# Optics Bench / 光学平台

A [DeepSeek Harness](https://github.com/deepseek-ai) client plugin: an interactive optical
bench for a **single-pixel projection** setup. Place devices on a 3D table, edit them in a
2D x–y view with draggable coordinate-axis handles, and trace a source-driven beam through
the system with live first-order quantities.

一个 DeepSeek Harness 客户端插件：面向**单像素投影**光路的交互式光学平台。在 3D 台面摆放器件，
在 2D x–y 视图用可拖拽的坐标轴投影手柄调整位置，并对源驱动光路做实时追迹与一阶量读数。

## Install / 安装

```bash
dsh plugin add github:He-Baiquan/dsh-optics-bench
```

After install, open **Optics bench / 光学平台** from the left sidebar.

安装后从左侧栏打开「光学平台」。

## Features / 功能

- **3D optical table** (default 1.2 m × 1.2 m, adjustable). Device height is fixed at
  z = 100 mm (planar optics); the table, posts and camera remain viewable in 3D.
  **3D 光学台面**（默认 1.2 m × 1.2 m，可调）；器材高度固定 z=100 mm（平面光路），3D 仍可看台面/立柱/相机。
- **2D x–y view** with a bottom x-axis and left y-axis. Each device projects onto both axes
  with a **draggable handle**: the x-handle sets only x, the y-handle sets only y. Dragging a
  device body moves x/y together; blank drag pans, wheel zooms, "Fit" refits.
  **2D x–y 视图**：底边 x 轴、左边 y 轴；每个器件向两轴投影并各有一个**可拖手柄**（x 手柄只改 x、y 手柄只改 y）；
  拖器件本体同时改 x/y；空白平移、滚轮缩放、「适应」重新 fit。
- **Multiple devices + active selection**: place 0..many of each kind (source / DMD / scene /
  detector / lens); pick one **active** device per kind (●) to take part in the beam, the rest
  are gray standby (○). Add/remove via the header **Devices** menu; reorder any device with ↑/↓.
  **多设备 + 活动选择**：每类可放 0..多个，选一个**活动**设备（●）参与光路，其余灰色备用（○）；
  头部「增减设备」菜单添加/删除；↑/↓ 调任意设备顺序。
- **Source-driven ray tracing**: LED → DMD on-state reflection (vertical hinge, y-off-axis
  illumination) → projection lens → scene → collection lens → detector. The scene defaults to
  **transmit** (rays continue straight through); optional **diffuse** scatters at the scene.
  The collection lens is passive and the detector is a sink. Blocked/missed rays are counted.
  **源驱动追迹**：LED → DMD 开态反射（铰链竖直、y 离轴照明）→ 投影镜头 → 场景 → 收集镜头 → 探测器；
  场景默认**透射**（光线直行穿过），可选**漫反射**；收集镜头被动、探测器终点；被拦/未命中光线计数。
- **First-order quantities** (when coaxial): magnification, working F/#, defocus, NA, Airy
  radius, geometric blur, projected pixel; dashed image-plane guides make defocus visible.
  **一阶量**（共轴时）：放大率、工作 F/#、离焦、NA、Airy 半径、几何弥散、投影像素；像面虚线导引让离焦可见。
- Align-to-axis, table resize, export/import JSON, and browser localStorage autosave.
  对齐光轴、台面尺寸调整、导出/导入 JSON、浏览器 localStorage 自动保存。

## Usage / 用法

1. Open the plugin from the sidebar; switch between **3D table** and **2D axis** in the header.
   从侧栏打开；头部切换 **3D 台面** / **2D 光轴**。
2. Use the **Devices** menu to add a source/DMD/scene/detector/projection lens/collection lens,
   or delete the selected device. Click ● in the device list to choose the active device of a kind.
   用「增减设备」菜单添加光源/DMD/场景/探测器/投影透镜/收集透镜，或删除所选；列表点 ● 选该类活动设备。
3. Drag devices (or their axis handles in 2D) to position them; edit parameters in the right panel.
   拖器件（或 2D 轴手柄）摆放；右侧面板改参数。
4. Read the live first-order quantities and warnings; reorder with ↑/↓ if the active chain order
   (source < DMD < scene < detector) is flagged.
   看实时一阶量与警告；活动链顺序（光源<DMD<场景<探测器）被标时用 ↑/↓ 调整。

## Limitations / 限制

- No DMD on/off pattern modulation, no reflective scene, no illumination condenser/light pipe,
  no real lens prescription (.zmx), no PSF plot, and no single-pixel reconstruction.
  不做 DMD 图案调制、反射式场景、照明聚光镜/光管、真实镜头处方(.zmx)、PSF 图、单像素重建。
- Device height is fixed (z = 100 mm); positioning is in the x–y plane.
  器材高度固定（z=100 mm）；摆放在 x–y 平面。
- Paraxial thin-lens model; NA is estimated from the first lens aperture of each group.
  近轴薄透镜模型；NA 按每组首片透镜口径估算。
- The default collection aperture is D = 80 mm so the full transmitted field passes. An old
  D = 20 mm layout blocks edge rays in transmit mode and raises a `collectCut` warning
  (increase D or switch the scene to diffuse).
  默认收集口径 D=80 mm 让全部透射视场通过；旧 D=20 mm 布局在透射下会拦边缘光并给 `collectCut` 提醒（增大 D 或切漫反射）。

## License / 许可证

[MIT](./LICENSE) © 2026 dsh-optics-bench contributors.
