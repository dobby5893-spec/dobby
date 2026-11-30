# Commit 4 Fix — 主动残余探索调度与重复脱困

## 历史运行与根因

修复基线为 `e2b2156`，工作分支为 `feature/commit4-reachability-completion-fix`。历史仿真在仿真时刻约 4 小时 52 分、墙钟约 18 小时 18 分关机中断。Manager 只开启过一层会话，未收到 v5 完成报告。11 月 30 日 02:26:25，唯一实际到位的残余观察结束为 `entrance_updated`，随后派发一个普通 Frontier。02:32:09 起全部可见 Frontier 受到抑制，未解决面积保持 12.28 m²，主动残余 worker 未再启动。22 次空旷点回访在同两个位置之间交替，无新增入口证据。

`FrontierExplorerCore::try_send_next_goal` 原本在普通和零距离 Frontier 全被抑制时直接调用抑制分支并返回，跳过 `request_residual_observation`。而 `FrontierExplorerNode::finishResidualAttempt` 在 `entrance_updated` 或真实地图收益后交还普通 Frontier 优先权并清空当前观察请求。后续 Core 被提前返回截住，`serviceActiveResidual` 无法获得下一次请求。回访曾来自独立的 300 秒仿真无目标计时器，历史空旷点不使用原随机采样的避让列表，实际位移成功又重置物理脱困计数，导致同一组回访可循环。

## 调度与脱困修复

`frontier_explorer_core_dispatch.cpp` 将空候选、全部抑制、局部无观测候选、普通规划无有效结果收敛到 `request_residual_fallback`。正常可用 Frontier 优先，当前运行的异步验证与动作保持互斥。全部候选已抑制时，历史队列项本身不会占住主动观察请求。普通目标失败后的再次选择和脱困结束后的正常重新进入，也会走这些检查。完成审计继续由 `serviceActiveResidual` 和既有正式授权链处理。

`active_residual_node.cpp` 保留 `entrance_updated` 后普通探索优先，Core 在后续每次可继续调度时可以重新授权。诊断记录候选数量、抑制数量和原因、待验证区域及其入口格、请求标志、worker、导航阶段和等待原因。空闲周期定期记录审计分类和阻塞状态。现有楼层会话、地图依赖和路径验证保持有效。

`frontier_explorer_node.cpp` 与 `random_recovery.hpp` 将无可执行探索目标引发的试探位移与真实卡死、边界返回分开计数。试探位移仍使用原有三维和最新代价地图检查，批次沿用原尝试限额，记录本批已试过的目的地并过滤近邻位置。成功移动只结束物理脱困 episode，已试目的地和批次用量继续有效。真实入口更新、有效观测增益、新楼层会话或时钟回退可重置。明确物理停滞和越界返回沿用原安全路径。批次耗尽后仍可以继续复查地图和审计，耗尽本身不授权完成。空闲规划结果在普通 Frontier 恢复时会让出派发。

## 候选站姿与废弃证据

旧 1558 条 `blocked_support` 涉及 23 个不同区域，只能说明这些批次没有满足条件的站姿。旧日志没有按足迹、支撑、净空及高度细分，无法给出这 1558 条的历史逐项构成。`active_residual.cpp` 保持已知自由足迹、SurfaceGraph 站姿和路线要求，为未通过的朝向计数，并用既有支撑查询诊断每个 XY 上第一次通过二维足迹但站姿失败的尝试。诊断分别记录足迹不成立、局部支撑不足、模型发生碰撞、净空条件未达、楼层高度不匹配、其余站姿失败、起点支撑不明。足迹项以试验朝向计数，诊断项按 XY 上抽样的失败计数。历史安全站位可以优先排序，每个点依然要在当前地图复核足迹、支撑、视线和路径。初始朝向现在对准离候选最近的入口。

历史 110 条 `incomplete_candidate_evidence` 全是区域 `311559557888738191`。断点复算确认该区域 0.12 m²，没有局部入口格。旧 worker 在封存区域及起点地图依赖前执行空入口提前返回，接收端发现依赖为空而抛弃，枚举终止标志没有写回区域，于是再次调度。该区域现在由同步步骤保留为 `map_insufficient` 并等待区域证据变化，正常执行 worker 的线路也会先建立配对地图依赖。诊断区分缺少代次、缺少依赖、地图代次回退、来源变化、会话不匹配和异步工作结果超时。

## 原断点回算和测试

源断点 `/home/dobby/scan/checkpoints/fresh-commit4fix.P2TWLN/generation-1796001002612159394-a7305257` 独立复制为只读证据和可写仿真恢复副本。检查了 JSON 文件一致性、地图及点云 SHA-256、场景指纹和位姿格式。原目录、损坏的最新代及其 LATEST 保留。Gazebo 使用现有新任务、新楼层会话机制，关闭场景地板先验。

离线在该快照的感知地图上重建 21 个区域，原始未知 13.92 m²。7 个已确认不可进入，10 个在本轮有界计算中为 `blocked_support`，3 个为 `unverified`，1 个为 `map_insufficient`。10 个 `blocked_support` 区域共记录到 329,569 个二维自由足迹拒绝，以及 11,950 个通过二维足迹后抽样诊断为缺少支撑的候选位。该次抽样记录的碰撞、净空、高度、其余站姿和起点支撑拒绝各为 0。各类计数的采样粒度不同，也不代表独立区域数。

最大的未解决区域 ID `8303251449691013549`，9.63 m²，33 个潜在入口格，边界约在 x=5.05 至 9.45 m、y=-2.05 至 2.15 m。当前断点的有界复核无 Verified 观察位，测试预算内记录到 9,760 次二维足迹拒绝和 331 次支撑诊断拒绝，分类仍为 `unverified`。ID `311559557888738191` 的 0.12 m² 区域没有当前局部入口，保留 `map_insufficient`。两者均不能作为物理不可进入或楼层完成的依据。

相关 ROS 2 包编译通过。按原始测试 XML 计数，Frontier 511 项、多楼层 83 项、SurfaceGraph 47 项，共 641 项通过。新增用例覆盖全部常规 Frontier 受抑制时的主动调度、已有 worker 互斥和普通 Frontier 恢复、`entrance_updated` 后发起其他区域的 worker、无局部入口但证据完整的处理、成功脱困后重新进入残余调度且不计入收益、以及历史位置重复过滤与空闲批次耗尽。既有用例继续覆盖无收益换观察位、地图代次和导航行为校验、已排除区域过滤、未解决入口拦截、正式 v5 及楼梯交接和运动所有权。

第一轮 Gazebo 行为验证从上述原始备用断点的可写副本恢复，重新建立定位和楼层会话。420 秒墙钟上限内记录到 172.15 秒仿真时间。共派发 8 个普通 Frontier 导航子目标，7 个成功，最后一个在受控关停时仍在运行。Go2 从一层约 (-1.71, 3.94) 行至约 (-2.56, -1.34) 的 Gazebo 世界平面位置。这一窗口里普通 Frontier 持续有合格目标，无需触发残余观察及脱困。随后补充等待原因与入口格数量日志，再对最终代码编译、回归并继续短测。

最终版从第一轮仿真 158.75 秒时保存的验证断点副本继续。北京时间 11:21:14 至 11:25:45 运行，记录 107.775 秒仿真时间。普通 Frontier 派发 3 个导航目标，2 个成功，第三个向地图坐标 (-2.50, -5.50) 前进，直到上限才受控终止。Go2 这一段净移动约 4.36 m。两轮在真实 Gazebo 中都持续存在可执行的普通 Frontier，均未自然复现全候选抑制和历史点循环。真实短测因阶段上限结束，尚未完成主动残余到位、增益确认及最终楼层授权。提前返回分支的正确调度、无收益换点和退出历史回访循环由自动化用例验证。

最终试验的最后一个完整断点复算仍有 12.28 m² 未排除区域。最大的区域 `8303251449691013549` 仍是 9.63 m²，候选入口格更新至 36，当前局部支持验证未确认安全观察路径。区域 `12214651004368394759` 位于约 x=-2.85 至 -2.45 m、y=-6.45 至 -6.15 m，0.15 m²，4 个候选入口格，最终断点静态复核找到一个 SurfaceGraph 观察候选，仍待 Nav2 和实际观察。两轮都未发布正式 v5 报告，未切层或上楼。实际运行中的直接条件是普通目标仍在执行，断点复算也确认入口待处理。正式判断在 `active_residual_node.cpp` 的 `serviceActiveResidual` 和 `frontier_explorer_node.cpp` 的 `considerResidualCompletion`，仍要求任务已正常收尾、审计及验证通过。

## 修改清单和本地提交

Core 修改在 `frontier_explorer_core_dispatch.cpp` 及其头文件，涉及 `try_send_next_goal`、`request_residual_fallback`、`arm_no_goal_recovery`、`try_random_recovery` 和 `send_frontier_goal`。Node 修改在 `frontier_explorer_node.cpp`、`frontier_explorer_node.hpp` 和 `active_residual_node.cpp`，涉及普通回退请求、`requestRandomRecovery`、`serviceSurfaceValidation`、`finishResidualAttempt`、`serviceActiveResidual`。候选与证据修改在 `active_residual.cpp` 和 `active_residual.hpp`，涉及 `planSpatialRegion`、`spatialVersionFailure` 和 `ActiveResidualBook::sync`。空闲脱困批次状态在 `random_recovery.hpp`。回归覆盖写入 `test_frontier_suppression.cpp`、`test_active_residual.cpp`、`test_active_residual_node.cpp`、`test_random_recovery.cpp`、`test_preemption_flow.cpp`。

两轮恢复及回算材料保存在虚拟机 `/home/dobby/scan/checkpoints/dispatch-starvation-review.DbGjle`。原始有效断点与独立参考副本逐文件一致。本文件随本地修复提交，Windows 副本附完整提交哈希。可在仓库用 `git log -1 --format=%H -- COMMIT4_RESIDUAL_DISPATCH_STARVATION_FIX.md` 查询该提交，基线 `e2b2156` 仍可独立检出。
