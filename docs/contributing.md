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
# 全量测试（103 个单元测试）
pytest tests/ -v

# 带覆盖率
pytest tests/ --cov=. --cov-report=term-missing
```

测试设计原则：**不依赖硬件、不依赖真实图片**，用合成画面验证算法链。
硬件粘合层（`mavlink_bridge.py`、`camera_real.py`、`mavlink_sitl.py`）需真实
飞控/摄像头/网络，属于集成测试范畴，不在单元测试覆盖范围内。

## 提交规范

- 使用清晰的提交信息，前缀约定：`feat:` / `fix:` / `docs:` / `refactor:` / `test:` / `chore:`
- 一个 commit 只做一件事
- 推送前确保 `ruff check .` 和 `pytest tests/` 都通过

## 安全红线

涉及真机飞行的改动，必须：
1. 不修改 `SafetyConfig` 的默认保守行为（`simulation_mode` 默认禁止真实解锁/起飞）
2. 真机测试拆桨，先做 `DO_MOTOR_TEST` 验证电机转向
3. 保持遥控器手动接管（接收机 UART1）随时可用
