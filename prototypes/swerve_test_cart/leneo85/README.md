# LeNeo Ø85 轮装入现有舵轮

[着地总装及等比例对照图](wheel_swap.png) · [带颜色的装配 STEP](module.step)

以先前的 [Ø152 舵轮 STEP](../wheel152/module.step) 为基准，更换轮胎、轮辋和轮侧抱紧接头，保留原 Ø8 × 135 mm 贯通轴及两侧支承。其余零件随轴心整体下降 33.5 mm。图中的浅棕色板是原设计的 12 mm 厚局部车架样板。

| 平地名义高度 | Ø152 基准 | LeNeo Ø85 |
|---|---:|---:|
| 地面至轴心 | 76 mm | 42.5 mm |
| 地面至胎顶 | 152 mm | 85 mm |
| 地面至车架安装面（样板底面） | 211 mm | 177.5 mm |
| 地面至样板上表面 | 223 mm | 189.5 mm |
| 地面至模块最高螺钉 | 276 mm | 242.5 mm |
| 地面至驱动背板最低边 | 57 mm | 23.5 mm |

Ø85 轮的胎顶到轮叉顶板下表面还留有 51.5 mm。车架安装面高于 100 mm 目标 77.5 mm。高度均按直立、轮胎无压缩、平地接触测量。驱动背板的间隙也会随轮胎压缩或陷土而减小。

装配 STEP 重新导入后检查了零件包围尺寸和直行位置的实体干涉。按源文件的轮毂外廓将整圈扫过，轮组到所检查的轮叉、轴承座及安装紧固件至少留有 15.9 mm。LeNeo 采购清单给出实心胎 Ø85 × 33.4 mm、Ø8 抱紧式六角联轴器。原项目 STEP 明确将轮毂标为接口示意。实际安装前须确认购入的轮芯和紧固件能让原设计的 Ø8 轴穿到另一侧轴承，尤其是轮外侧的中心孔。此版本是 CAD 试装，尚未进行实物验证。

## 模型来源

- 轮胎规格和轮侧联轴器取自 [LeNeo 配件清单第 12 项](https://github.com/llros007/leneo/blob/6777d1e3deddc612535128f6b4d67b6f5eca575d/hardware/BOM.md#item-12)。
- 轮辋和轮毂引用 [LeNeo 原装配 STEP](https://github.com/llros007/leneo/blob/6777d1e3deddc612535128f6b4d67b6f5eca575d/hardware/leneo.step) 的左轮参考件，重新与本舵轮的轴线对中；STEP 胎体在原外圈模型与轮辋之间补了名义侧壁。渲染图的胎纹使用 [LeNeo 左主动轮胎面网格](https://github.com/llros007/leneo/blob/6777d1e3deddc612535128f6b4d67b6f5eca575d/simulation/assets/leneo_description/meshes/cad/left_drive_wheel_link__rubber.obj)。[上游几何来源说明](https://github.com/llros007/leneo/blob/6777d1e3deddc612535128f6b4d67b6f5eca575d/simulation/assets/leneo_description/LICENSES.md)
- [生成脚本](wheel_swap.py) 的两个位置参数依次为上述上游 STEP 和 OBJ。其余零件从相邻目录的 Ø152 总装读取。
