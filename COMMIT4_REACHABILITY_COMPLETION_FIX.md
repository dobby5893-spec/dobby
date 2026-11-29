# Commit 4 Fix：按实际可进入空间完成楼层探索

本次在虚拟机 `/home/dobby/scan` 的独立分支 `feature/commit4-reachability-completion-fix` 实施，基线为 `a60018ebcea8a9866fae85f28b7717f596bab097`。基线工作区干净。原始 checkpoint `/home/dobby/scan/checkpoints/fresh.fnFOfc/generation-1795793669436396048-208016b7` 先复制并核验清单中的地图和点云 SHA-256。离线分析读取只读参考副本，Gazebo 使用独立的可写副本。

## 原因

原 `FloorCoveragePolicy` 在受管理模式中依赖残余审计提供排除格。普通 Frontier 通过可达性过滤、双圆柱模型和 SurfaceGraph 检查目标或附近观察位，仍无法到达时会暂时放弃该候选。这个结果没有正面的物理阻隔证据，不能直接授权楼层完成。与此同时，旧 `extractResidualLayout` 在找不到已知自由边界时把整个未知连通块回填为观察目标。随后 `planSpatialRegion` 尝试对整块未知区做封闭和不可观测证明，两个流程因此使用了不同的判定范围。无法满足全空间证明、尚未观察到支撑、规划搜索失败或观察无收益，都可能让剩余未知面积长时间阻止 v5 授权。

## 通行判定

`floor_ingress.hpp` 复用当前配对 Floor Map 的网格和 Go2 的双圆柱配置。它根据 OctoMap 中实际占据的机身高度截面生成几何阻断格，按双圆柱在任意朝向都包含的内接圆计算保守阻隔，并且只在整格的连续中心位置均被阻挡时排除该格。完全覆盖当前层中心足端支撑带的已观测自由体积也可以判定为真实挑空。未知或部分观测的支撑带继续保留。网格连通允许穿过尚未确认的格和斜邻居，地图边沿也作为可能进入的一侧，防止将地图裁切当成已观测墙。整块残余区没有任何可能的站位连通时，才分类为 `verified_inaccessible`。这是当前层平地目标高度范围内的判定，楼梯上、下楼仍走原有独立安全流程。单个体素的分类不变。

`extractResidualLayout → classifyResidualIngress → ActiveResidualBook::sync` 保留原始未知区 ID 和完整面积。物理阻隔已确认的区域进入共享排除掩码，`FloorCoveragePolicy`、Frontier 和残余审计使用这份同源结果。其余区域沿已知与未知交界提取潜在入口。开口未证实、支撑或净空信息不足、导航失败、地图暂时不匹配、以及预算耗尽都保留证据缺口。若地图出现新的开口，下一份配对地图会重建入口和掩码，允许恢复原先排除区域的搜索。动态障碍物与已观测的长期几何在占据图上没有独立的语义标签，临时的导航失败不会建立不可进入证据。当前几何发生变化时，排除和授权均重新核对。

## 主动观察和授权

`FrontierExplorerCore::try_send_next_goal` 在现有 Frontier 候选不足时请求入口观察。`serviceActiveResidual → planSpatialRegion → beginResidualNav2Check → dispatchResidualPath` 按潜在入口的有效视线覆盖及路线代价排序，并沿用已知自由足迹、SurfaceGraph 站姿和路径、Nav2 Floor3D 真实返回终点与运动所有权复核。到达并稳定后，仍要求新鲜激光帧与 OctoMap 的来源时间戳精确匹配。增益窗口聚焦实际可见的入口格，统计 Unknown→Free 和 Unknown→Occupied。真实增益后由 Frontier 优先评估新显露通道。无增益时仍可尝试其他不同观察位置。观察位置去重、历史记录、异步令牌和路径安全保持有效。

`ResidualAudit::status → considerResidualCompletion → verifyFloorCompletion → MultifloorManager::acceptFloorCompletion` 允许合法不可进入残余通过 `VERIFIED_WITH_RESIDUALS`，并在 v5 提交原始未知格索引和通行模型。Manager 按本地机器人配置重算物理通行结论，同时检查区域标识、面积、未知格、版本及任务会话，并在新的配对地图上复核 pending handoff。新开口、缺失的证据、未处理的普通目标或主动观察均会阻止或撤销授权。零残余仍用原流程。三份新地图、十秒稳定性、实测安全站姿、任务与楼层会话、停止与运动所有权、楼梯检测及步态、二层恢复都沿用原有要求。

## 修改范围

`floor_ingress.hpp` 增加同源物理入口判断。`residual_region_audit.hpp`、`floor_coverage_policy.hpp` 和 `frontier_explorer_core_dispatch.cpp` 汇总入口分类、复用排除并协调普通探索转入残余观察。`active_residual.hpp`、`active_residual.cpp`、`active_residual_node.cpp` 和 `frontier_explorer_node.hpp/.cpp` 更新簿记、入口视点调度、实际增益范围和授权入口。`FloorRegionEvidence.msg`、`FloorCompletion.msg`、`floor_completion_v5.hpp` 和 `multifloor_manager.cpp` 增加最小通行证据、校验和失效处理。`test_floor_ingress.cpp` 和 CMake 增加针对模拟传感器观测地图的回归。Nav2 参数、SurfaceGraph 核心算法、MRTSP、Livox、FAST-LIO、OctoMap 融合、楼梯控制和原 checkpoint 保留。

## 原断点离线复算

以原会话一层高度 `z=-0.208311 m` 和实测起点重建同样的 23 个残余区域，合计 12.63 m²。新入口连通检查在这份图上用时 4.3 ms。R04、R05、R07、R09 和 R23 共 1.26 m²，由真实机身高度占据和连通关系确认不可进入。它们的原始格仍为 Unknown，已从主动观察调度及完成阻塞条件中移除。

R06、R10 和 R18 共 0.58 m²，有限次回算找到至少一条经过 SurfaceGraph 验证的**观察位路径**。这是继续实地观察的依据，入口本身是否能穿过仍待实测。R01、R02、R03、R08、R11、R12、R13、R15、R16、R17、R19、R20、R21 和 R22 共 10.64 m²，有限回算未确认能安全到达且观察入口的站姿，保留 `blocked_support`。R14 的 0.15 m² 未解析出与已知格相邻的有效入口，范围和支撑证据仍不足，保留 `map_insufficient`。共 18 个、11.37 m² 的剩余区域仍需处理，完成授权取决于其中的入口证据。

R01 面积 8.21 m²。由 821 个原始未知格构成，其中 59 个中心格被实际机身高度占据排除，其余 762 个在保守连通检查中仍有进入可能。候选入口集中在地图坐标 `x≈8.45 m, y≈-2.05 至 -0.85 m` 的 13 个边界格。它们是同一条边界上的候选格，入口宽度与 Go2 实际安全支撑仍需确认。有限回算没有验证一条通往合格观察位的 SurfaceGraph 路径。前版的 65,678 个未知细体素没有参加本次通行判定。全部 23 个区域的坐标范围、候选入口、区域状态、选择的观察位及阻塞原因见 Windows `D:\robot\commit4_reachability_regions.csv`。

保守判定的限制在于，只使用当前楼层可接受的足端高度带及 Go2 双圆柱的朝向无关内接截面。净空或支撑不完整、未观测的绕行方向和地图边界都保留不确定性。回算没有把剩余区域的距离、面积或观察失败次数当作完成依据。

## 自动化验证

本次编译 `frontier_exploration_ros2` 与 `go2_multifloor_exploration` 通过。按各包原始 JUnit 测试结果计数，`frontier_exploration_ros2` 506 项、`go2_multifloor_exploration` 83 项、`go2_surface_3d_planner` 47 项，合计 **636 项通过，0 失败、0 错误**。其中新增 8 项入口单元测试，覆盖已观测的实心阻断、狭窄开口、宽入口与高处投影遮挡、另一侧入口、缺少三维证据及计算超时、完整观测到的挑空与未知支撑、导航失败和合法排除及开口重现。现有用例继续覆盖 Nav2 到达与点云/地图增益、v5 稳定发布、异步动作取消与楼梯交接安全。测试使用离散的观测点和自由体素作为输入，没有给探索算法提供场景碰撞模型。

此外新增 ROS 回归用例，在实际导航到达回调之后、建立观察基线之前注入匹配时间戳的点云和已更新入口，验证系统记录 `entrance_updated` 并交回 Frontier，未知体素增益计数保持为零。该用例初次读取了已被新快照回收的活动区域，改从持久观察历史取结果后通过，原有断言保留。

## 实际 Gazebo 验证

各轮均使用隔离 ROS 域、独立 checkpoint 可写副本和 `continuous_ground_floor:=false`。第一轮于北京时间 12:43 启动，原 OctoMap 成功载入，最终运行至仿真 63.1 秒。FAST-LIO 反复输出 `No Effective Points`，恢复稳定性门槛没有通过，无法建立 `map → odom → base_link`，Manager 没有打开楼层探索会话。这轮在确认启动阻塞后受控停止。

第二轮于 12:47 启动，恢复定位后在仿真 13.65 秒激活一层会话。普通 Frontier 的连接子目标在 44.28 秒完成。残余入口调度器处理 25 条任务结果，原离线已排除的 5 个相同区域 ID 未再次派发观察任务。区域 `4978248714450921286` 的主动观察经 Floor3D 返回 27 个路径位姿，真实终点复核通过，Go2 于仿真 96.79 秒到达，Nav2 返回成功。两段任务使 Go2 从恢复点在 XY 方向净移动约 2.9 m。R01 在本轮依然有 13 个候选入口格，计算结果为 `blocked_support`。

第二轮还暴露出入口格已在观察基线建立前转为已知的边缘情况。到达后的匹配地图将其更新为已知，旧处理仍要求选中格维持 Unknown，产生唯一一条 `stale_map`，原因是 `observation_baseline_region_changed`。最终补丁在已匹配的到达地图上识别这种输入，转入 `entrance_updated` 后重新评估，不把基线前地图变化计成本次观察的增益。第二轮在 360 秒墙钟上限受控停止，没有生成 v5 报告。真实观测增益、Manager 消费正式完成授权及合法上楼仍须经过相应运行阶段才能确认。

第三轮用第二轮仿真 76.59 秒的独立断点副本，在北京时间 12:58:37 至 13:02:08 做 210 秒墙钟短测。最终代码对同一残余区域再次自主申请观察位，Floor3D 的 14 位姿路径和返回终点复核通过。Go2 在仿真 35.125 秒实际到达，37.795 秒的匹配融合图触发 `entrance_updated`，记录 0 个计入的新增体素和 0 次 `stale_map`。普通 Frontier 在仿真 38.50 秒重新派发目标，证明入口复判后能返回原探索流程。到 61.585 秒仿真受控结束时，这个新目标仍在执行。三轮均未发布正式 v5，也未触发楼梯交接或二层探索。R01 的候选入口安全观察条件仍需要实际证据，且短测结束时普通导航尚未完成，因此未达到楼层完成条件。

## 本地提交和回滚

本报告随 `feature/commit4-reachability-completion-fix` 的修复一起提交。Windows 交付副本附最终提交哈希。在虚拟机可用 `git -C /home/dobby/scan log -1 --format=%H -- COMMIT4_REACHABILITY_COMPLETION_FIX.md` 读取同一个提交。要在独立工作分支比较或恢复原行为，以 `a60018ebcea8a9866fae85f28b7717f596bab097` 建立新的分支即可。已复核原始 checkpoint 和参考副本逐文件一致。
