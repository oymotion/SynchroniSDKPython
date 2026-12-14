# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller 打包配置：目录版（onedir，启动快、子进程不再重复解包）。

构建（仓库根目录执行）：
    python -m PyInstaller "Test Cases/Automation/Dashboard/dashboard.spec" --noconfirm `
        --distpath "Test Cases/Automation/Dashboard/dist" `
        --workpath "Test Cases/Automation/Dashboard/build"

产物：
    Test Cases/Automation/Dashboard/dist/SensorDashboard/SensorDashboard.exe
分发：
    整个 SensorDashboard 文件夹压缩后发给别人，解压双击 exe 即可。
运行目录：
    exe 同级会生成 Test Reports/ 与 Dashboard/state/；脚本的 bin/日志也会留在
    Test Cases/Automation/ 下（目录版不会清空临时目录）。
"""

from pathlib import Path

from PyInstaller.utils.hooks import collect_all, get_package_paths

DASHBOARD = Path(SPECPATH).resolve()
AUTOMATION = DASHBOARD.parent
TEST_CASES = AUTOMATION.parent

datas = []
binaries = []
hiddenimports = ["numpy", "psutil"]


_SKIP_DIRS = (DASHBOARD / "build", DASHBOARD / "dist", DASHBOARD / "state")


def _collect_tree(root: Path, dest: str, pattern: str) -> None:
    for file in root.rglob(pattern):
        if "__pycache__" in file.parts:
            continue
        # 跳过上一次的打包产物 / 运行状态，否则会把 _internal 里的脚本递归再打一遍
        if any(skip in file.parents for skip in _SKIP_DIRS):
            continue
        datas.append((str(file), str(Path(dest) / file.relative_to(root).parent)))


# 测试脚本与手工用例以数据形式打进目录，运行时从 exe 同级目录读取
_collect_tree(AUTOMATION, "Test Cases/Automation", "*.py")
_collect_tree(TEST_CASES / "Manual Cases", "Test Cases/Manual Cases", "*.md")

# NiceGUI 的前端静态资源必须一起打包
pkg_datas, pkg_binaries, pkg_hidden = collect_all("nicegui")
datas += pkg_datas
binaries += pkg_binaries
hiddenimports += pkg_hidden

# sensor 自带 PyInstaller hook（负责把 sensor/bin/sensor.dll 打进去）
_, sensor_root = get_package_paths("sensor")
hookspath = [str(Path(sensor_root) / "pyinstaller_hooks")]

a = Analysis(
    [str(DASHBOARD / "app.py")],
    pathex=[str(DASHBOARD), str(AUTOMATION)],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=hookspath,
    excludes=["nicegui.testing", "selenium", "pytest", "matplotlib", "PyQt5"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="SensorDashboard",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
)
coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    name="SensorDashboard",
)
