# 羽毛球动作采集（Xsens + MANUS + 压力垫 + 球拍 IMU）

实时采集 Xsens MVN 人体动作并重定向到 SMPL-H，同时采集 M1616M 压力垫和 TB100 球拍 IMU；离线工具负责重定向、回放和转换成 IMUHOI 训练数据。

## 目录结构

```
bmcap/                      库代码（不直接运行）
├── paths.py                项目根、output、SMPL-H 模型、球拍 OBJ、IMUHOI 仓库的默认路径
├── utils.py                select_device、主机时钟采样、unique_dir
├── rotations.py            四元数 / 旋转矩阵 / 轴角 / 欧拉角
├── smplh.py                SMPL-H body model 加载与调用、运动学树、关节名表
├── timeline.py             按主机时间对齐多路数据的时间轴缓冲
├── replay.py               读取一次录制的三路数据并对齐到同一时间轴（回放用）
├── racket_mesh.py          球拍 OBJ/贴图加载、自动对齐、线框后备
├── xsens/
│   ├── mvn_udp.py          MVN UDP (MXTP) 解包 + 原始 CSV 写入
│   ├── retarget.py         MVN 段姿态 → SMPL-H（身体 / 手指 / 扭转处理）
│   └── realtime.py         实时线程：UDP 采集 → 重定向 → 定期保存 .pt
├── sensors/
│   ├── serial_io.py        串口读取线程、解析线程
│   ├── m1616m.py           压力垫解析、量程配置、显示 / CSV 方向
│   ├── tb100.py            球拍 IMU 解析
│   └── runtime.py          压力 + IMU 采集运行时（零点标定、CSV 记录、时间轴）
├── viz/
│   ├── qt_gl.py            pyqtgraph / OpenGL 公用工具
│   ├── realtime_viewer.py  实时窗口：压力热力图 / 球拍 IMU / SMPL-H 人体
│   ├── replay_viewer.py    回放窗口：同样三个面板 + 播放 / 暂停 / 拖动进度
│   ├── imuhoi_figure.py    IMUHOI 序列的多帧配图（aitviewer 离屏渲染）
│   ├── imuhoi_browser.py   IMUHOI 序列浏览 / 选帧（q/e 切换序列，m 标记帧）
│   └── smplh_playback.py   aitviewer 离线回放（仅人体）
├── manus.py                MANUS 手套 CSV → SMPL-H 手部
└── imuhoi/
    ├── convert.py          实时录制 → IMUHOI 序列
    └── edit.py             IMUHOI 序列切片 / 裁剪 / 球拍位移重定锚
scripts/                    命令行入口（只做参数解析）
legacy/noitom/              旧的 Noitom 动捕流程（IMUHOI 的 demo_badmin.py 仍在用）
assets/racket/              球拍 OBJ 模型与贴图
docs/                       传感器资料（M1616M 手册、TB100 协议 tb100_doc.json 等）
output/                     所有采集与转换结果（不入库）
```

所有脚本都可以在任意工作目录下运行，默认路径由 `bmcap/paths.py` 按仓库位置解析。SMPL-H 模型默认位于 `<PhD>/datasets/smpl_models/smplh/neutral/model.npz`，IMUHOI 仓库默认位于同级目录 `../IMUHOI`。

## 环境

采集、回放和 aitviewer 查看都在 Windows 的 `SAGE` conda 环境中运行，需要先 `conda activate SAGE`。直接调用 `python.exe` 而不激活环境时，numpy 的 MKL DLL 找不到，会在启动时崩溃（`0xc06d007f`）。依赖见 `requirements.txt`。IMUHOI 转换需要 pytorch3d，目前只有 WSL 的 `SAGE` 环境里有。

Windows `SAGE` 里的 aitviewer 1.14.2 是用 `--no-deps` 装的，只补了它运行时真正用到的依赖（moderngl、moderngl-window、imgui、omegaconf、roma、usd-core、websockets）。这样做是因为直接 `pip install aitviewer` 会把 torch 升级成 2.x CPU 版、numpy 升到 2.x，还会装上 PyQt6（pyqtgraph 会因此换 Qt 绑定）。aitviewer 默认的 PyQt6 窗口由 `bmcap/viz/smplh_playback.py` 自动换成 PyQt5 窗口。`pip check` 会报 aitviewer 缺 PyQt6 / black / isort / opencv-contrib，可以忽略。重装命令：

```powershell
pip install moderngl==5.12.0 moderngl-window==3.1.1 imgui==2.0.0 omegaconf roma joblib websockets usd-core
pip install --no-deps aitviewer==1.14.2
```

## 实时采集

```powershell
python scripts/capture.py                           # Xsens + 压力垫(COM10) + 球拍 IMU(COM4)
python scripts/capture.py --disable-dual-sensor     # 只采 Xsens
python scripts/capture.py --disable-xsens           # 只采压力垫和球拍
python scripts/capture.py --headless --duration-sec 60
python scripts/capture.py --self-test               # MVN 解包自检，不需要硬件
```

- Xsens Network Streamer：UDP、MXTP02（Position + Orientation Quaternion）、端口 9763；本机运行时 Host 填 `127.0.0.1`。
- 启动后压力垫自动做 3 秒零点标定，标定完成才开始写压力和同步 CSV；窗口下方按钮可以重新标定或重置 IMU 零位。
- 带窗口运行时，重定向线程会丢弃积压的旧帧以降低显示延迟（原始 MVN CSV 不受影响）。需要每一帧都保存到 `.pt` 时，加 `--xsens-keep-stale-retarget-frames`，或者用离线重定向。

每次运行输出到 `output/realtime_timeline_sync/<时间戳>/`：

| 文件 | 内容 |
|---|---|
| `xsens_mvn_udp/mvn_pose_segments.csv` 等 | Xsens 原始段位置和四元数，每行带主机时间戳 |
| `xsens_mvn_udp/xsens_mvn_smplh_realtime.pt` | 重定向后的 SMPL-H 序列（`pose/root_orient/pose_body/pose_hand/trans/betas/host_perf_ts_s/...`）；异常退出时用 `_checkpoint.pt` |
| `dual_sensor/imu.csv` | 球拍姿态（人体坐标系四元数）与加速度 |
| `dual_sensor/pressure.csv` | 16×16 压力（`p_0..p_255`，单位 g，已减零点） |
| `dual_sensor/sync.csv` | 每个 IMU 帧配上时间最近的压力帧 |
| `*/clock_sync.csv` | 主机 wall clock 与 perf_counter 的对照点 |

三路数据都带 `time.perf_counter()` 主机时间戳（`host_perf_ts_s` / `imu_host_ts` / `pressure_host_ts`），对齐时用它。

## 回放录制

```powershell
python scripts/replay.py 20260730_202440                 # 写时间戳或完整文件夹路径都行
python scripts/replay.py 20260730_202440 --speed 0.5 --start-sec 15
python scripts/replay.py 20260730_202440 --body realtime  # 用采集时保存的 .pt，加载快但会缺帧
python scripts/replay.py 20260730_202440 --dry-run       # 只加载并打印各路数据的帧数、时间范围
```

- 窗口和实时采集一样：压力热力图、球拍 IMU 姿态、SMPL-H 人体，人体视图里的球拍握住时跟随右手掌。三路数据按采集时的主机时间戳同步。
- 控制：`Space` 播放 / 暂停，`←` / `→` 后退 / 前进 1 秒（按住 `Shift` 为 5 秒），`Home` 回到开头；下方有进度条、倍速和循环。
- 人体默认用全部 MVN 帧：第一次回放某个录制时离线重定向一遍，缓存成 `<录制>/xsens_mvn_udp_smplh.pt`，之后直接读缓存。
- 长录制会占用较多内存（3 分钟约 0.5 GB 网格数据）。内存紧张时用 `--body realtime`。

## 多帧配图（IMUHOI 格式序列）

先在 aitviewer 里逐条浏览、选帧：

```powershell
python scripts/browse_imuhoi.py                                       # output/imuhoi_realtime/ 下所有序列
python scripts/browse_imuhoi.py 20260730_202329 20260730_202440       # 只看指定序列
```

- 人体、球拍（握持时橙红、松开时灰色）、右手接触小球随帧播放；`q` / `e` 切换上一条 / 下一条序列（按住 Ctrl 跳 10 条、Alt 跳 50 条），每条序列第一次打开时计算几秒，之后缓存。
- `m` 标记 / 取消标记当前帧，`n` 清空本序列的标记；aitviewer 自带的 `Space` 播放 / 暂停、`,` / `.` 单帧前后、`G` 跳到指定帧。
- 右上角 "Frame picker" 窗口显示当前帧号、时间、握持状态和已标记的帧；每次标记都会在终端打印可直接运行的出图命令，例如 `python scripts/vis_imuhoi_frames.py 20260730_202329 --frames 640 652 664 676`。

再按选好的帧出图：

```powershell
python scripts/vis_imuhoi_frames.py                                   # output/imuhoi_realtime/ 下所有序列
python scripts/vis_imuhoi_frames.py 20260730_202440 --frames 464 476 488 500
python scripts/vis_imuhoi_frames.py 20260730_202440 --interactive     # 同一场景在窗口里打开，可旋转后导出
```

- 每条序列取 3-4 帧（默认 4 帧：以持拍时球拍转速最快的时刻为中心，在 1.2 秒内均匀取），按时间顺序沿 x 轴从左到右排开。配色沿用 IMUHOI `vis_IMUHOI.py` 的预测配色（金黄人体、橙红物体），白底、无地面；透明度按参考图的渲染颜色调过。结果保存为裁掉白边的 PNG，放在 `output/figures/`。
- 球拍姿态来自 TB100。转换得到的 `obj_trans` 是 IMU 加速度二次积分、未做漂移校正，几秒后就离手很远，所以默认把握把锚定在右手掌上：压力判定为握持时跟随右手掌，松开时停在松开的位置。`--racket-position data` 按文件里存的 `obj_trans` 画。
- 接触：握持时球拍为橙红色，未握持时为灰色，右手掌的蓝色小球表示接触；`--foot-contact` 显示脚踝接触，`--alpha-gradient` 使用 IMUHOI 叠帧的透明度渐变（0.30 到 0.95）。
- 在 WSL 和 Windows 的 SAGE 环境都能运行，默认离屏渲染，不弹窗口。IMUHOI 格式里没有手指姿态，所以手是张开的。

## 离线工具

```powershell
# Xsens 原始 CSV 文件夹 → SMPL-H
python scripts/xsens_to_smplh.py --mvn-dir output/xsens_mvn_udp/test04

# MANUS 手套 CSV → SMPL-H 手部（--visualize 直接打开 aitviewer）
python scripts/manus_to_smplh.py --csv output/manusTakes/xxx_MMZ_L.csv

# 用 aitviewer 查看任意 SMPL-H .pt（只有人体）
python scripts/view_smplh.py output/realtime_timeline_sync/<时间戳>/xsens_mvn_udp/xsens_mvn_smplh_realtime.pt

# 实时录制 → IMUHOI 序列，然后切片并附加球拍网格标定
python scripts/to_imuhoi.py convert --sequence 20260730_202440
python scripts/to_imuhoi.py slice output/imuhoi_realtime/20260730_202440.pt --start 100 --end 700
python scripts/to_imuhoi.py crop  output/imuhoi_realtime/20260730_202440_f100_700.pt --start 200 --end 600

# 列出串口
python scripts/port_probe.py
```

## Legacy：Noitom 流程

`legacy/noitom/fit_noitom_smplh.py` 把 Noitom Calc 的 Bone-Quat CSV 拟合成 SMPL-H，可选叠加球拍 `sync.csv` 在 aitviewer 中查看。IMUHOI 的 `demo_badmin.py` 和 `test/noitom_smpl_retarget_diagnostics.py` 按文件路径加载它，所以文件位置和函数名不要随意改动。
