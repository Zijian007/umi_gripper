# UMI 夹爪开发进度

## 当前状态

2026-12-29 · Codex · `mac-zijian` 开发、`agi-dc` Python 3.10 离线验证 · `refactor/wholebody-service`（基于 `98e4304`）。[串口、标定预检与归一化反馈](../api.md#只读预检)已通过离线验证。Ruff 通过，pytest 61 通过、0 失败、0 跳过，覆盖模拟总线堵转和停止写入。真机未运行。

2026-11-28 · Codex · `g2-dc`。转为 src 布局，避免工作区根目录遮蔽可编辑安装。Wholebody 调用公开 Gripper 接口。 [配对记录](records/2026-11-28-g2-body-session.md)

更新于 2026-11-23 · Codex · `lab5`

| 项目 | 状态 |
|---|---|
| 分支 | `main` @ `b377603`，包含工作区改动 |
| 最近验证 | 在 `lab5` 通过 33 项 UMI 离线测试。验证了 wheel 安装、公开导入、标定 JSON 读取和三个维护命令入口 |
| 已完成 | 应用统一使用 `umi_gripper.Gripper`。同一串口共享会话，标定换算归入配置模块，模拟总线归入测试目录 |
| 待验证 | 真机三点标定、试跑及关闭 |

2026-11-22 的 [清理验证](records/2026-11-22-cleanup.md) 和 [运行时重构记录](records/2026-11-22-shared-runtime.md) 对应当时的版本。

交接时检查分支和工作区状态。安装和使用步骤分别见 [安装教程](../install.md)、[使用教程](../usage.md)。
