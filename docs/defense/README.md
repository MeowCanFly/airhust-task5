# AirHust 第五关答辩材料入口

> 最终生产代码基线：`ef1e4fb`
>
> 最终整机候选：`b8afaae`（生产代码与基线一致）
>
> 整理日期：2026-12-05
>
> 材料范围：只包含 Markdown，不修改任务书 PDF、接口消息和生产 launch。

## 1. 第一次参加时按什么顺序读

所有人先读：

1. [零基础术语手册](glossary.md)：ROS、坐标、`valid/visible`、setpoint、APF 等概念；
2. [一页团队协作总览](team-overview.md)：四人的边界和整机结果；
3. [答辩与演示脚本](demo-script.md)：两分钟、五分钟、十分钟讲稿和失败后备方案。

然后按角色深入：

| 角色 | 必读材料 | 包内代码手册 |
| --- | --- | --- |
| 集成 | [集成答辩指南](integration.md) | [mission_control 零基础手册](../../src/mission_control/docs/defense-guide.md) |
| 视觉 | [视觉答辩摘要](vision.md) | [perception_vision 零基础手册](../../src/perception_vision/docs/defense-guide.md) |
| 点云 | [点云答辩摘要](pointcloud.md) | [perception_pointcloud 零基础手册](../../src/perception_pointcloud/docs/defense-code-guide.md) |
| 避障 | [避障答辩摘要](avoidance.md) | [planning_avoidance 零基础手册](../../src/planning_avoidance/docs/DEFENSE_AND_CODE_GUIDE.md) |

做证据核对时再读：

- [最终验收报告](../final-acceptance.md)；
- [提交评测就绪度](../evaluation-readiness.md)；
- [集成验证记录](../../src/mission_control/docs/validation.md)；
- [接口契约](../interfaces.md)。

模块包的最终代码讲解以包内“答辩与代码讲解手册”为准；根目录模块摘要用于十分钟演示和交叉提问。包内的 `final-handoff.md`、`defense-notes.md`、`FINAL_REPORT.md` 作为历史验收与详细数据附录，其顶部会明确标出历史版本。

## 2. 当前可以统一宣布的结论

### 完成

- 最终候选 seed 42、7、2026 三个不同布局均到达 `DONE`；
- 三道二维码分别为 `doubao`、`qianwen`、`pangu`；
- 默认两道门链路、QR、PAD、LAND 全部走通；
- 动态首门布局和六点搜索已进入最终代码；
- “稳定途中门道 hint”在 seed 42、2026 真实触发；
- gate/2 越窗后可以回到安全对齐搜索，不再在旧窗外路径死等；
- 视觉 PR #113 后，seed 2026 默认 launch 两门错侧为 0；
- seed 2 原始相机架次 PASS，视觉发布链完成独立审计；
- 该生产代码基线 CI 通过，文档收尾时重新执行集成 `61/61 + 6/6` 通过。

### 未完成或不能宣称

- 不是最终 10/10 seed；
- 不是门 + 环双项加分；
- 不是近柱 Livox 零回波已修复；
- 不是 #47 的全部受控失锁/固定偏航/异常注入实验已穷尽；
- 不是最终 `ef1e4fb` 全工作区仍然等于历史 258 项测试；
- 不是最终三 seed 已重新计算全部落点误差和碰撞净空。

## 3. 三分钟必须背下的数据

| seed | QR | 结果 | 关键说明 |
| ---: | --- | --- | --- |
| 42 | `doubao` | DONE 69.60 s | 30.85 s 真实触发途中 hint |
| 7 | `qianwen` | DONE 73.50 s | 第二个随机布局，完整两门和降落 |
| 2026 | `pangu` | DONE 75.45 s | 32.00 s 触发 hint；#113 后两门无错侧 SAFE_HOLD |
| 2 | `doubao` | DONE 92.85 s | 原图诊断 PASS；hint 未触发，正常 point4 三帧锁存 |

最终候选最小遥测目录：

```text
~/airhust_data/final-10seed-b8afaae/seed42-20261205-141950/
~/airhust_data/final-10seed-b8afaae/seed7-20261205-142956/
~/airhust_data/final-10seed-b8afaae/seed2026-20261205-143959/
```

seed 2 证据：

- [raw bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-raw-camera-20261205.bag)
- raw SHA-256：
  `f490edf57d092fa464c1b039045afab7d7852f5619e670308f76a21656b3c5bf`
- [visual audit](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-visual-audit-20261205.tar.gz)
- visual audit SHA-256：
  `9e765d8e0831059c1249dc6cf669c25195b3d0b2f44006bddf0ae29b5590bd3e`

seed 42 hint 审计：

- [minimal telemetry](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-pr114-hint-pass-minimal-telemetry-20261205.bag)
- telemetry SHA-256：
  `a37fe46684608c0bb53a4ba41d382d5c639d8dd4e3303ea8b85d69df70e4675e`
- [visual audit](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-pr114-hint-pass-visual-audit-20261205.tar.gz)
- visual audit SHA-256：
  `65d69f3351ec49013d36b282110b50a5bc19a30abaa038f3695e04fc9209ba9e`

#113 seed 2026 原图证据：

- [evidence tar](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-evidence-20261205.tar.gz)
- audit SHA-256：
  `292b309ab26462b8f59126087c6814e393ba17eb58421fc2714ad9d367b027fa`
- [raw bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-final-raw-camera-20261205.bag)
- raw bag SHA-256：
  `7c160aa1c5b596d88031da0051685f17043659c4b93bbf20f418264d15e833e7`

下载入口统一在 GitHub Release `m2-sim-data-v1`。答辩展示时应先用下载文件重新核对 SHA-256。

## 4. 证据等级

| 等级 | 本项目例子 | 能证明 | 不能证明 |
| --- | --- | --- | --- |
| 当前逻辑回归 | 集成 `61/61 + 6/6` | 状态、时序、启动契约在当前文件上通过 | Gazebo 实际飞行 |
| 最终 CI | `ef1e4fb` run `47491585056` | 干净 CI 构建/测试 | PX4 动力学和真实传感器 |
| 同输入回放 | 视觉原图与位姿回放、点云 bag | 指定输入下算法和接口行为 | 新 seed 必复现 |
| 最终整机 | 42/7/2026、seed2 | 已列布局的真实闭环 | 10/10 或所有未跑布局 |
| 历史整机 | `cdda418` 258 tests、旧落点和净空 | 历史阶段曾达到 | 最终提交同数字且新复测 |
| 设计说明 | “计划支持门环双项” | 代码中保留什么 | 已经实现和验收 |

**唯一可接受的答辩方式：** 先说证据属于哪一级，再给结论。不能把设计、单测、历史实飞和最终多 seed 混成一句“都完成了”。

## 5. 最终代码包含哪些关键修复

| PR/提交 | 修复 | 答辩价值 |
| --- | --- | --- |
| #106/#107 | 动态首门布局和原子 run_id 参数 | 随机门不再只依赖 seed42 固定点 |
| #109/#112/#110 | 预测锚定、episode 锚点闩锁、恢复去抖 | 抑制 SAFE_HOLD 重入漂移和门区振荡 |
| #111 | 越窗后回到对齐 | 不再要求飞机在窗外满足旧 CROSS blocker |
| #113 | 第二门侧墙误识别修复 | seed 2026 门/2 错侧从 63 个可见 stamp 降为 0 |
| #114 | 稳定途中 hint 和空流重新搜索 | 已看到门时不再因未到旧点而错过；越窗安全位置可恢复搜索 |
| #115 | 视觉最终证据文档 | 把发布链审计和证据边界归档 |

不要说某个 PR 由整个团队共同“随手修了”。要说明输入现象、根因、修改边界和证据。

## 6. 上台前自检

### 当前材料自检

2026-12-05 在 `ef1e4fb` 文档工作区执行：

| 项 | 结果 |
| --- | --- |
| `python src/mission_control/test/test_state_machine.py` | 61/61 |
| `python src/mission_control/test/test_evaluation_contract.py` | 6/6 |
| Python 3.8/当前环境语法 | 以仓库 CI 和本地执行结果为准 |
| Gazebo | 本轮未启动，避免扩展验证和争用 |

### 个人自检

- [ ] 能不用稿说出自己的输入、输出和失败边界；
- [ ] 能解释一个真实失败案例，不只讲成功；
- [ ] 能说出自己模块“不负责什么”；
- [ ] 能指出对应代码文件和至少两个测试/证据；
- [ ] 能区分当前三 seed 与历史 cdda418；
- [ ] 遇到不知道的细节，会指向 `validation.md`、Release 和代码，而不是临场编数字。

## 7. 推荐答辩顺序

1. **40 秒总览**：任务、四人分工、四条数据流；
2. **2 分钟主线**：起飞、柱区、两道门、QR、PAD、LAND；
3. **每模块 60–90 秒**：负责什么、核心算法、一个失败案例；
4. **90 秒证据**：最终三 seed、seed2、hint、#113、CI；
5. **40 秒边界**：10-seed、门环双项、近柱回波、受控异常实验；
6. **20 秒收尾**：安全优先、证据可核验、基础主线可提交。

## 8. 推荐统一开场

> 我们完成的是一条以穿门为主线的可集成任务链。点云把 Livox 回波变成 `map` 系障碍，视觉把门、二维码和地面图片变成任务观测，mission_control 决定阶段和目标，planning_avoidance 是唯一 setpoint 发布者。最终候选在 seed 42、7、2026 三个不同布局上都到 DONE，seed 2 原图架次也通过并完成视觉审计。当前我们主动保留 10-seed、门环双项和近柱原始零回波这些边界，不把设计意图写成验收结果。

## 9. 推荐统一收尾

> 这套系统最重要的不是“最后显示 DONE”，而是每个 DONE 都能回溯到 commit、seed、感知输入、状态迁移和控制输出。我们也有意保留失败边界：数据无效就 SAFE_HOLD，恢复需要连续稳定输入，无法恢复就 ABORT。这样评委会看到一条可解释、可验证、没有使用测试真值控制飞机的基础主线。
