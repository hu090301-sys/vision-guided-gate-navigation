# Contributing

感谢关注本项目。这是一个基于视觉的自主无人机导航项目，欢迎通过 issue 和 PR 贡献。

## 开发环境

```bash
# 1. 创建虚拟环境（推荐 Python 3.10+）
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate

# 2. 安装依赖（含开发依赖）
pip install -e ".[dev]"
# 或
pip install -r requirements.txt
```

## 代码风格

本项目使用 [ruff](https://github.com/astral-sh/ruff) 统一风格，配置在 `pyproject.toml`。

```bash
# 检查
ruff check .

# 自动修复
ruff check . --fix
```

## 测试

```bash
# 全量测试（203 个单元测试）
pytest tests/ -v

# 带覆盖率
pytest tests/ --cov=. --cov-report=term-missing
```

测试设计原则：**不依赖硬件、不依赖真实图片**，用合成画面验证算法链。
硬件粘合层（`mavlink_bridge.py`、`camera_real.py`、`mavlink_sitl.py`）需真实
飞控/摄像头/网络，属于集成测试范畴，不在单元测试覆盖范围内。

> 真机安全提醒：保持遥控器手动接管（接收机 UART1）随时可用。
> 完整清单见 `README.zh-CN.md` 的「真机安全清单」一节。

## 待办工作项

[`docs/work-queue/`](work-queue/README.md) 里的 01–06 已全部完成，文件作为记录保留：每一项都写了
背景、步骤、完成标准和禁止事项，可以照着复跑。不做完这些也能提交 PR，但涉及 SITL 数字的改动
需要能重新生成对应的日志。

## 提交规范

- 使用清晰的提交信息，前缀约定：`feat:` / `fix:` / `docs:` / `refactor:` / `test:` / `chore:`
- 一个 commit 只做一件事
- 推送前确保 `ruff check .` 和 `pytest tests/` 都通过
