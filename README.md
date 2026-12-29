# 3×3 可转动魔方（3D 打印 · 螺钉弹簧版）

57 × 57 × 57 mm，单位 mm，Z 轴向上，全局间隙 0.25 mm（FDM 适配）。

- `make_cube.py` / `rubiks_cube.*`：v1 外观模型（26 块，不可转动）。
- `make_cube_v2.py` / `rubiks_cube_v2.*`：v2 螺钉弹簧机构，33 件可转动魔方。
- `打印与装配说明_v2.md`：零件清单、五金件、打印参数、装配步骤与验证结果。

## v2 文件

| 文件 | 内容 |
|---|---|
| `part_core.step/.stl` | 核心块 ×1（6 根 Ø4.5 芯柱，M3 底孔） |
| `part_center.step/.stl` | 中心块 ×6（裙边 R7.5，导向孔、弹簧沉孔） |
| `part_cap.step/.stl` | 中心盖 ×6 |
| `part_edge.step/.stl` | 棱块 ×12 |
| `part_corner.step/.stl` | 角块 ×8 |
| `rubiks_cube_v2.step/.stl` | 装配总成（33 件，57³ mm） |
| `rubiks_cube_v2.preview.glb` | 彩色装配预览，+X 红 −X 橙 +Y 绿 −Y 蓝 +Z 白 −Z 黄 |
| `part_*.preview.glb` | 单件彩色预览 |

## 重新生成

```sh
python make_cube_v2.py
```

需要 `build123d`、`trimesh`、`numpy`，以及 `~/.lemon-cad/cadtools.py` 中的 `preview()` 函数（输出预览 GLB 时使用）。

## 硬件（每面一套，共 6 套）

- M3 × 16 内六角圆柱头螺钉 × 6（头径 ≤ Ø5.5）
- 压缩弹簧 × 6（外径 ≤ Ø5.5，线径 0.5，自由长约 8 mm）

## 已验证

- 5 类零件 BRep 全部有效，STL 重新读入均为水密。
- 装配态 33 件干涉 0 对；顶层 0°–90° 每 5° 扫掠 0 碰撞。
- 卡脚兜住量：角块 0.31 mm、棱块 0.91 mm。

未做真实打印与手感测试。
