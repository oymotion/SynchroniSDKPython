# Dashboard — Sensor SDK 自动化测试台

一个本地 Web 界面，把「扫描用例 → 选设备 → 运行 → 看日志 → 出报告」串成一条流水线。
基于 NiceGUI 构建，默认监听 `http://127.0.0.1:8688`。

## 它能做什么

- 按**设备型号 + MAC 后缀**选目标设备（数据来自 `config.py` 的 `DEVICES` 与 `TARGET_IDENTITY`）。
- 按章节浏览用例清单：章节来自 `Generalized/` 通用脚本与各设备专项目录，标题/优先级/状态
  由 `Manual Cases/<型号>/NN_xxx.md` 的手工用例补充。
- 运行方式：单条点击即跑、运行本章、一键运行全部（排除手工）、一键运行自动化（仅 `auto`）。
- 实时查看脚本输出，半自动用例的 `input()` 提示在界面上弹出「确认继续」按钮。
- 自动判定结果：优先取脚本末尾 `结论: PASS/FAIL/SKIP`，无结论时按退出码兜底。
- 生成与 `Test Reports/` 现有风格一致的 HTML 报告。
- 失败（FAIL/ERROR）用例自动打包证据 zip：SDK 日志 + bin + 终端输出 + 环境信息。

## 目录与文件

| 文件 | 职责 |
|---|---|
| `app.py` | 界面入口与交互逻辑（NiceGUI，`python Dashboard/app.py`） |
| `catalog.py` | 用例目录扫描：脚本 + 手工用例 md → 章节/用例清单 |
| `runner.py` | 单个用例执行器：子进程 + 实时输出 + 人工确认 + 结果判定 + 证据收集 |
| `state.py` | 结果持久化（`state/results.json`）与历史运行记录 |
| `report.py` | 生成 HTML 测试报告 |
| `runtime.py` | 源码 / 打包(exe) 两种模式下的目录定位 |
| `dashboard.spec` | PyInstaller 打包配置（onedir） |
| `dist/` | 打包产物（`SensorDashboard/SensorDashboard.exe`） |
| `build/` | 打包中间文件（可删除，不参与运行） |
| `bin_logs/` | bin 录制输出目录 |

## 快速开始（源码模式）

在 `Automation` 目录下：

```powershell
python Dashboard/app.py
```

启动后浏览器自动打开 `http://127.0.0.1:8688`。

使用流程：

1. 右上角选「设备型号」与「MAC 后缀」。
2. 左侧选章节，中间列出该章用例。
3. 点单条用例运行，或「运行本章」「一键运行全部」「一键运行自动化」。
4. 半自动用例弹出提示时点「确认继续」。
5. 运行结束后点「生成报告」，或「打开报告目录」查看。

## 打包（exe 模式）

仓库根目录执行：

```powershell
python -m PyInstaller "Test Cases/Automation/Dashboard/dashboard.spec" --noconfirm `
    --distpath "Test Cases/Automation/Dashboard/dist" `
    --workpath "Test Cases/Automation/Dashboard/build"
```

产物：`Test Cases/Automation/Dashboard/dist/SensorDashboard/SensorDashboard.exe`。
分发时把整个 `SensorDashboard` 文件夹压缩，解压后双击 exe 即可，无需 Python 环境。

exe 运行目录：

- 报告写入 exe 同级的 `Test Reports/`；
- 状态/日志写入 exe 同级的 `Dashboard/state/`；
- 脚本的 bin/日志仍落在打包进去的 `Test Cases/Automation/` 下（目录版不清临时目录）。

## 关键约定

- **端口**：默认 `8688`，被占用时顺延；已有一个实例在跑时直接复用并打开浏览器，不重复启动。
- **能力不硬编码**：章节是否显示、用例是否能跑都由 `device_specs/*.py` 的 spec 与
  `DeviceInfo` 运行时结果决定（如 11 角度 / 12 磁力计仅在对应流能力存在时显示）。
- **自动化类型**：`auto`（自动）/ `semi-auto`（半自动）/ `manual`（手工），报告按类型区分。
- **多设备（05 章）**：需要第二台设备时，界面会显示「第二台设备」选择条，未选则跳过相关用例。
- **运行参数**：工具脚本的可调参数在详情弹窗里填写，以 `SYNC_<常量名>` 环境变量注入，
  脚本用 `common.env_*` 读取。
- **证据包**：只有 FAIL/ERROR 用例才打包 zip；PASS 用例的临时日志目录会被清理。

## 相关文档

- 自动化框架总体说明：`../README.md`
- 设备能力 spec：`../device_specs/`
- 手工用例（能力覆盖权威规格）：`../../Manual Cases/`
