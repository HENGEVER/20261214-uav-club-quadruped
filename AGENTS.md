# 给 AI 代理的说明

- 配置仿真环境：按 [docs/07-AI环境配置手册.md](docs/07-AI环境配置手册.md) 操作（`tools/setup_simenv.sh` 配置，`tools/verify_simenv.sh` 验证）。
- 红线：代码里不能读裁判真值（`danger_truth`、`/ground_truth`、`/Odometry_gazebo` 等），见 [docs/01-赛题解读.md](docs/01-赛题解读.md) 第 5 节。
- 改动走分支和 PR，不直接推 `main`。
