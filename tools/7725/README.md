# OV7725 USB 台架测试

把 OV7725 装在 OpenMV 上，通过 USB 连接电脑，在 OpenMV IDE 查看画面、PnP 和候选速度。相机采图、检测、跟踪和计算都在 OpenMV 上运行。

当前精简版入口是 `PnP/main.py`，流程为：

`RGB565 QVGA → 灯条检测与配对 → PnP → 目标跟踪 → 速度控制 → IDE 终端`

程序不包含 UART、MAVLink、飞控遥测、模式切换、文件日志或 CPU 活跃率统计，也不会创建 CSV/JSON。速度输出带 `BENCH` 标识。

当前绘图调用针对设备固件 **OpenMV 5.0.0** 适配。文字和十字坐标使用 `(x, y)` 元组，候选连线使用 `(x0, y0, x1, y1)` 元组；例如 `img.draw_string((2, 2), "BENCH")`。对应实现见 [5.0.0 绘图源码](https://github.com/openmv/openmv/blob/v5.0.0/modules/py_image.c#L1165-L1324)。此处按固件版本确定调用格式。

检测返回对象也按 5.0.0 适配：`blob.pixels`、`x/y/w/h/cx/cy`、`rotation`、`elongation`、`code`、`rect` 均直接读取属性；颜色统计读取 `stats_roi.l_mean/a_mean/b_mean`。轴线使用 `image.get_major_axis_line(blob)` 和 `image.get_minor_axis_line(blob)`，填充率使用 `image.get_solidity(blob)`。对应 [Blob 字段](https://docs.openmv.io/v5.0.0/library/omv.image.Blob.html)、[统计字段](https://docs.openmv.io/v5.0.0/library/omv.image.Statistics.html)及[几何函数源码](https://github.com/openmv/openmv/blob/v5.0.0/modules/py_image.c#L4987-L5074)。这些接口替换保留原来的几何量定义和筛选阈值。

## 复制到 OpenMV

只复制 `PnP` 目录里的以下七个文件，放在 OpenMV 同一目录，然后在 OpenMV IDE 运行 `main.py`。

| 文件 | 用途 |
| --- | --- |
| `main.py` | 主循环、图像显示、终端输出 |
| `config.py` | 标定、台架姿态、检测和控制参数 |
| `camera_ov7725.py` | 相机初始化、固定曝光、启动 VSYNC 测速 |
| `armor_detect.py` | 灯条、颜色、配对与四点提取 |
| `pose_solver.py` | PnP 和坐标转换 |
| `target_tracker.py` | 中心关联、三维确认、短时预测 |
| `visual_servo.py` | NED 候选速度和 yaw |

七个文件的源码总量小于 60 KiB。磁盘实际占用还取决于文件系统分配单元，复制前检查 OpenMV 可用空间。

`tests` 是电脑端测试，不用复制到 OpenMV。`detection` 保留此前的完整适配版，仍有通信依赖；此次 USB 精简测试只使用上表中的七个文件，两个目录不要混放。

## 首次测试与标定

默认 `CALIBRATION_CONFIRMED=False`。此时可以看画面、灯条、中心和 FPS；三维解算与速度有效输出等待标定确认，终端会显示：

```text
BENCH CONFIG=CALIBRATION_UNCONFIRMED
BENCH FPS=... valid=0 state=CONFIG_UNCONFIRMED vN,vE,vD_mps=NA ...
```

`config.py` 中的内参和畸变仍是 OV5640 参考值。按当前 OV7725 的镜头、焦点、QVGA 分辨率和图像方向重新标定，填入以下参数后再将确认开关设为 `True`。

- `INTRINSICS=(fx, fy, cx, cy)`
- `DIST_COEFFS=(k1, k2, p1, p2, k3)`
- `CALIBRATION_CONFIRMED=True`

同时核对 `TARGET_POINTS_T_M` 的实际尺寸和点序，以及 `R_BC/T_BC_M` 的安装方向和光心偏移。当前模型是两灯条中心线间距 0.135 m、端点间距 0.055 m；外参沿用相机朝下、机头在画面下方的安装，光心在机体参考点前方 0.14 m、下方 0.04 m。

启动时会打印 OV7725、RGB565、320×240、曝光请求/回读和实测 `capture_fps`。默认请求曝光 2500 µs，通过标准曝光接口设置；关闭夜景自动降帧后测量七次 VSYNC 上升沿。回读必须为正且测速前后保持一致，允许曝光行量化导致其与请求略有差异。异常会中止初始化并给出原因。

相机接口对应 [OpenMV 4.5.9 OV7725 驱动](https://github.com/openmv/openmv/blob/v4.5.9/src/omv/sensors/ov7725.c)。`capture_fps` 是启动采集频率，主循环的 `FPS` 包含检测、PnP、绘图和终端开销；实际数值以板端测试为准。

## 台架输入和速度含义

没有飞控遥测，程序使用 `config.py` 中明确配置的固定假设：

```python
BENCH_ENABLE = True
BENCH_ATTITUDE_DEG = (0., 0., 0.)       # roll, pitch, yaw，单位度
BENCH_VELOCITY_NED_MPS = (0., 0., 0.)   # N, E, D，单位 m/s
```

默认假设机体水平、朝北且静止。相机安装外参仍参与计算。若台架实际姿态不同，要修改假设或保持对应摆放；移动相机时，固定零速度假设不会提供真实运动补偿。

NED 速度中，`vN` 向北为正，`vE` 向东为正，`vD` 向下为正，单位均为 m/s。`yaw_rad` 是配置航向对应的弧度值。`pN,pE,pD_m` 是跟踪后的目标相对位置，单位 m。默认外参和零姿态下，画面右侧对应 E 负方向，画面下方对应 N 正方向；还会叠加相机光心平移。

终端每 500 ms 打印一次 `BENCH` 诊断：

| 字段 | 含义 |
| --- | --- |
| `valid=0`、速度 `NA` | 当前没有有效候选速度，例如未标定、禁用、循环超时或丢靶制动结束 |
| `valid=1` | 控制器产生候选速度；确认阶段或丢靶制动时可以是零速度 |
| `state` | ALIGN、CENTERING、PREDICT、HOLD、BRAKING 等控制状态 |
| `track` | ACQUIRING、MEASURED、PREDICTED、LOST 等跟踪状态 |
| `pose/reproj_px` | PnP 结果与重投影误差 |
| `center_px` | 跟踪的像素中心 |

`valid` 表示速度输出是否有效，不能单独用来判断本帧是否检测到靶；同时查看 `track` 和 `pose`。这些数据是在台架假设下计算的候选消息。

## 保留的控制行为

检测阈值、配对、PnP 和跟踪计算沿用原版。速度控制保留原有参数和逻辑：

- 目标高度 1.0 m；水平/垂直比例增益 0.45 / 0.35。
- 水平合速度上限 0.30 m/s，垂直速度上限 0.15 m/s。
- 水平/垂直加速度限制 0.50 / 0.30 m/s²。
- 对准且目标远离画面边缘后才允许下降，横向进入/退出门限为 0.10 / 0.16 m。
- 缺测期间竖直速度向零制动，短时预测上限 250 ms；失去可用位置后制动，超过 800 ms 结束候选速度输出。
- 保留目标切换处理、连续三维确认和到位持续确认。

控制更新间隔至少为 50 ms，每帧完成后检查一次；图像处理或采图较慢时，更新频率会随之降低。每次更新按实际时间间隔限制加速度，控制间隔超过 250 ms 时清空候选速度并报告 `LOOP_STALE`。

`HORIZONTAL_TARGET=True` 使用水平朝上靶面和配置姿态约束法向。关闭后采用自由 PnP，但相对位置转换仍保留原版的朝上法向检查；当前速度控制用途仍是水平靶台架测试。

## 验证

在 RM 根目录运行：

```powershell
python -B -m unittest discover -s tools/7725/tests -p test_bench.py -v
```

测试覆盖固定曝光、启动 VSYNC 和回调清理、异常曝光与 VSYNC 超时、未标定二维显示、标定后的检测到速度完整链路、坐标方向、限速与加速度限制、下降门控、丢靶制动、计时回绕及正常主程序入口。图像模拟对象按 5.0.0 检查坐标元组与整数类型，并覆盖调试模式 `0/1/2`、有/无目标、待标定/已标定及预测中心的显示。旧版独立坐标参数会在测试中触发同类 TypeError。

Blob 和 Statistics 模拟对象使用与 5.0.0 字段顺序一致的只读属性元组，数值字段不能调用，也不提供旧版轴线和填充率方法。几何函数模拟角点中点和最小矩形面积计算，覆盖形状筛选、红蓝灯条、GRAY/LAB 检测、合并颜色位图及检测到速度的完整链路。合成标靶使用整数轴线端点，避免用旧版方法对象掩盖接口错误。

实施时另使用修改前源码基线检查检测/PnP 计算逻辑一致，并以 1000 步模拟输入核对速度控制器与原版输出一致。源码比较会先统一新旧属性与几何函数的接口写法，再比较算法；绘图函数由上述严格接口测试单独验证。相关两项基线测试在没有临时基线时会跳过。电脑模拟验证不能给出实际模组帧率；复制到 OpenMV 后仍需检查启动诊断、画面、已知距离和速度方向。
