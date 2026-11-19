# 小工具候选：YCB 粗记号笔

用户希望用粗记号笔替代刷子候选，作为大锅铲的替换选项。本目录保存下载原件、几何检查和实际网格预览。2026-11-18 已接入部位标注、仿真资产与独立8次闭环诊断；标注仍待用户检查。试验结果以该批次分析文件为准。

- 来源：[YCB 官方模型页](https://ycb-benchmarks.s3.amazonaws.com/index.html)，物体 `040_large_marker`，Google 16k 扫描模型。
- 原始下载：[040_large_marker_google_16k.tgz](https://ycb-benchmarks.s3.amazonaws.com/data/google/040_large_marker_google_16k.tgz)。
- 许可：CC BY 4.0。作者：Berk Calli、Arjun Singh、Aaron Walsman、Siddhartha Srinivasa、Pieter Abbeel、Aaron M. Dollar。
- 下载原件 SHA-256：`393d956da5f6cfe50614829faf4755bdb786c7db95abc1488f3b60505b1e2740`，4,902,250 bytes。
- 实测主轴包围尺寸：120.89 × 19.61 × 19.20 mm；模型保持原始米制尺寸，未放大。
- 16,384 个三角面。原 OBJ 有纹理接缝导致的重复顶点；仅在检查副本中合并顶点后为单连通闭合网格，8,192 个顶点。下载原件未修改。
- `preview.png`：PyBullet TinyRenderer 对原始带纹理 OBJ 的两个角度渲染；`top_view.png` 为额外角度。不是生成式示意图。
- `geometry_check.json`、`provenance.json`：机器可读核验与来源。

任务区域：笔身、笔帽。沿扫描模型黑色笔帽/白色笔身的纹理边界，以模型局部Y=0.024m附近为切分面；面中心Y大于该值为笔帽，其余为笔身。笔身10695面、笔帽5689面。该模型是盖帽状态的刚体扫描，不包含独立拔帽机构或裸露笔尖；课程任务保持“指定部位拾取”。

- `review.html`：独立可交互检查页面，可旋转、缩放、选择任务和点击表面。
- `annotation_preview.png`：检查页面实际截图，绿色表示当前允许接触区域。
- `../../annotations/040_large_marker.json` 与同名NPZ：任务、部位与逐面标注。
- `../../simulation/040_large_marker/`：视觉网格、2个VHACD凸包碰撞体、URDF与资产描述。仿真假定质量25g，不作为实物参数标定结果。
- `../../../../outputs/execution_selection_20261118/marker_8/`：单独登记的笔身/笔帽 × 0/90度 × 有/无外部屏障诊断。未混入原5物体的算法对照。

体积更小、笔身更圆厚是值得测试的几何条件，不构成已经验证“更容易抓”的结论。后续需单独登记朝向、遮挡与部位任务，再和相同条件下的方法配对比较。
