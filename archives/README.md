# 项目原始资料归档

`source_inventory.json` 逐项记录原文件的虚拟路径、字节数、SHA-256，以及其在当前 R07 工程或分卷 ZIP 中的位置。

多套程序共享相同驱动，不同 CAD 版本也有大量相同零件。因此按内容去重保存，每条原路径均保留，恢复后仍得到原来的目录与文件。各 `materials-NNN.zip` 是独立 ZIP，不需要按二进制拼接。

在仓库根目录运行：

```powershell
python restore_materials.py --verify-only
python restore_materials.py --output restored-materials
```

恢复得到 `desktop-project/` 和 `cad-workspace/` 两个目录。程序使用 Python 标准库，恢复前验证归档与内容校验值；遇到目标位置已有不同内容的文件会停止，不覆盖。

范围包括循迹成功基线、R01–R07 抓取工程、推杆左右单侧诊断及方向标定、舵机标定工程、历史完整交付 ZIP、硬件核查与烧录记录、场地工程图、机械模型及建模脚本、底板加工图纸。临时工具缓存、Python 缓存和与小车无关的独立塔吊模型目录未归档。

R07 的 `firmware/R07/` 可以直接使用；历史资料恢复后应先阅读相应版本说明，避免把舵机或电机单项测试程序当作正式地图程序烧录。

聊天中最初六张微信临时照片在整理时已不存在于原路径；原始桌面交接 ZIP 也已不在原路径。现有接线 PDF、程序和交付包已纳入保存。
