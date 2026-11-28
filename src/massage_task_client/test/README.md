# 客户端测试与诊断工具

普通客户端回归包含字段校验、服务替身协议测试和 CLI 离线测试。它们验证请求侧的软件契约，运行时使用动态空闲非 66 域及 `ROS_LOCALHOST_ONLY=1`，不启动驱动、MoveGroup 或物理接触仿真。

`real_task_session_test.py` 使用完整 ROS/进程替身，覆盖四个入口的一次启动与提交、
已有节点拒绝、就绪身份、结果输出后的确认、取消、启动/通信失败及退出未确认时保留节点。
可直接运行 `python3 src/massage_task_client/test/real_task_session_test.py`，无需构建或加载 ROS。
这不能替代任务端的 C++ 和实际任务子进程测试；本次新增的相关用例须由用户重建后，
再通过 `scripts/real-colcon-test.sh` 在隔离域运行，不得用旧二进制结果验收新代码。

## DDS 候选配置

两份 XML 位于 `test/config`。仅 `BUILD_TESTING=ON` 时安装到 `share/massage_task_client/test/config`，无自动加载入口。`goal_response_1s.xml` 用于显式回复等待对照，可能增加取消等待；`cyclonedds_local_candidate.xml` 只供隔离兼容检查。生产默认及未知通信结果的 UNKNOWN 门禁保持。加载方式见 [常驻会话](../../../docs/operation/TASK_CLIENT_SESSION.md) 和 [DDS 观察操作](../../../docs/operation/DDS_OBSERVATION_RUNBOOK.md)。

## 显式力控集成回归

`press_force_sim_client.cpp` 是维护中的三滑块集成工具，使用 `isolated_slider` profile 和 2 N 目标，覆盖正常两周期保持、保持中取消锁存、新任务拒绝、绑定原会话恢复及恢复后任务。生产请求复用 `TaskRequestClient`；物理编排复用 `massage_task/test/press_force_mujoco_bridge.py`，不复制业务实现。

默认 `MASSAGE_TASK_CLIENT_BUILD_FORCE_INTEGRATION=OFF`，普通构建和 CTest 不运行此工具。显式启用前须构建同工作区服务夹具、准备 MuJoCo Python 依赖，并确认允许接触仿真。力控暂停期间不运行。以下为维护命令，不是已执行的验收记录：

```bash
colcon build --executor sequential --parallel-workers 1 \
  --packages-up-to massage_task massage_task_client massage_mujoco \
  --cmake-args -DBUILD_TESTING=ON -DMASSAGE_TASK_BUILD_REAL_DEMOS=ON \
  -DMASSAGE_TASK_CLIENT_BUILD_FORCE_INTEGRATION=ON
```

启用后 CTest 注册 `press_force_sim_integration`，标签为 `integration`，期限 150 秒。普通客户端测试使用 `ctest -LE integration`；集成检查可用 `ctest -R '^press_force_sim_integration$'`，均在 `build/massage_task_client` 下执行。自定义构建目录时用 `MASSAGE_TASK_CLIENT_FORCE_FIXTURE` 指向同工作区的服务夹具产物。

也可以显式调用统一运行入口：

```bash
python3 scripts/tests/run_press_force_integration.py \
  --client build/massage_task_client/press_force_sim_client \
  --server build/massage_task/press_force_sim_fixture \
  --output-root .agents/press-force-integration
```

入口在加载 ROS 前拒绝真机环境和缺失产物，每次生成独立证据目录；已有编排选择空闲非 66 域、核验唯一夹具端点，运行后保存客户端/服务端日志、反馈 CSV、物理状态及清理结果。失败保留证据，不自动重发业务请求。

这个模型不模拟 JAKA 固件或六轴运动学；通过集成检查不能证明真机恒力响应、物理停止上界或人体接触效果。

## 按压保持取消夹具

`press_hold_cancel_sim_fixture.cpp` 仍由 `scripts/tests/run_press_hold_regression.py` 调用，验证位置按压保持及取消。它与力控集成工具承担不同回归职责，不作为旧方案删除。
