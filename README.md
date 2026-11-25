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
│   └── smplh_playback.py   aitviewer 离线回放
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

实时采集在 Windows 的 `SAGE` conda 环境中运行，需要先 `conda activate SAGE`。直接调用 `python.exe` 而不激活环境时，numpy 的 MKL DLL 找不到，会在启动时崩溃（`0xc06d007f`）。依赖见 `requirements.txt`。IMUHOI 转换需要 pytorch3d，回放需要 aitviewer，这两个在 WSL 的 `SAGE` 环境里都有。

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

## 离线工具

```powershell
# Xsens 原始 CSV 文件夹 → SMPL-H
python scripts/xsens_to_smplh.py --mvn-dir output/xsens_mvn_udp/test04

# MANUS 手套 CSV → SMPL-H 手部（--visualize 直接打开 aitviewer）
python scripts/manus_to_smplh.py --csv output/manusTakes/xxx_MMZ_L.csv

# 回放任意 SMPL-H .pt（包括实时采集的结果）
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
