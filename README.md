# Zomassage_jaka

以下命令均在项目根目录 `Zomassage_jaka/` 执行。

## 柜内整表执行改造

本工程已增加“接触准备→上位机整次预计算→完整上传→柜内定周期执行”的链路。
按法保持位置往返并监测力；推、揉使用独立 YAML 恒力目标。正式执行不再逐次规划。
构建、配置、AddOn 包和上位机入口见 [柜内执行说明](src/jaka_driver/cabinet/README.md)。
首次部署按 [S5 柜内执行器部署操作指南](/home/robot/jaka_zomassage/CABINET_DEPLOYMENT_GUIDE.md) 逐步执行，先完成无运动安装检查，再做工装验证。
`real_techniques.launch.py` 默认选择柜内模式；原生产驱动入口保留，不能与柜内控制会话并行。
本轮仅做离线构建与 mock/仿真验证，未部署或进行真机运动。

## 1. 环境与构建

配置文件位于 `src/massage_bringup/config/`：

| 文件 | 配置内容 |
|---|---|
| `real_ptp.yaml` | 控制柜IP、工具/TCP |
| `driver_feedback.yaml` | 传感器健康状态码等驱动配置 |

`driver_feedback.yaml` 已按JAKA状态定义和实机回执配置 `ft_healthy_status_codes: [1]`：状态1为已启用，SDK读取错误或传感器错误仍拒绝。速度和加速度由轨迹与完成时间计算，沿用驱动现有约束；超出能力时延时完成原定次数，并报告原因。基坐标关系从加载的模型核验，并与实测TCP、用户坐标系核对。

环境依赖：ROS 2 Humble、uv、项目使用的MoveIt退出补丁overlay。首次使用或更新源码后执行：

```bash
./scripts/real-prepare-environment.sh
./scripts/real-colcon-build.sh
```
每个操作终端加载环境：
```bash
source scripts/real-env.bash
export ROS_DOMAIN_ID=66 ROS_LOCALHOST_ONLY=0
```


修改机械臂机柜力传感limit
```bash
ros2 service call /jaka_driver/set_ft_soft_limit \
  massage_msgs/srv/SetTorqueSensorSoftLimit \
  '{limits: [25.0, 25.0, 25.0, 3.0, 3.0, 3.0]}'
```

## 2. 连接机械臂并启动系统（终端1）

```bash
ros2 launch massage_bringup real_ptp_system.launch.py \
  use_massage_head:=true \
  driver_parameters_file:=src/massage_bringup/config/driver_feedback.yaml
```

这里只启动常驻的driver与MoveGroup。已有新版系统时跳过本步，不重复启动。
更新接口后由操作者安排重建和部署；以下命令不会自动重启现有进程。

四个 `run_*` 命令会各自启动新的 `real_technique_modules_node`，收到本次节点的就绪确认后
仅提交一次Goal。正常结束、结果交付及停稳收尾完成后自动退出任务节点。
发现已有任务节点时明确拒绝，不复用、不接管；不要同时预先启动 `real_techniques.launch.py`。

任务模型及参数仍由 `real_techniques.launch.py` 装配，自动调用固定使用
`start_real_system:=false`。如使用自定义设备参数，在每个执行任务命令的终端先设置
`export JAKA_TASK_DEVICE_PARAMETERS_FILE=/绝对路径/设备参数.yaml`，与driver使用同一份配置。
默认沿用安装目录的 `driver_feedback.yaml`。任务运行期间才会出现下降及三个手法Action入口。

## 3. 上电、使能（终端2）

```bash
python3 scripts/real_enable_robot.py
```

脚本依次登录、上电，收到上电成功反馈后等待1秒再使能。另开已加载环境的终端查看状态：

```bash
ros2 topic echo /jaka_driver/robot_states
```

## 4. 力传感器检测与校零

检测入口无参数：

```bash
ros2 run massage_task_client check_force_sensor
```

JSON显示启用模式、原始/补偿后的六维力/力矩、状态码与健康策略；`success` 表示读取结果，健康看 `health_known`、`health_state`、`healthy`，`UNKNOWN` 表示尚未确认。

检测和校零会等待当前被动查询释放SDK锁；其他操作占用控制权时返回 `BUSY`。

校零同样无参数，以当前装配体、当前姿态的传感器读数作为零基准。要求已登录、上电使能、停稳，处于idle且力控、servo、拖拽和机器人程序关闭：

```bash
ros2 run massage_task_client zero_force_sensor
```

已派发后的超时或Ctrl+C报告“校零结果未知”，未派发时明确“未提交校零请求”。

校零后，下一次 `run_*` 会创建新的任务节点并读取新基线。
若仍有旧任务节点等待收尾或恢复，应先处理其诊断，不能直接重启清除责任。

## 5. 下降到目标力

本命令自动启动本次任务节点，从当前位置沿基坐标系−Z下降：

```bash
ros2 run massage_task_client run_descend_to_force --target-force-n 5
```

唯一输入为目标力N，必须是有限数且 `0 < 目标力 < 13`。目标大于3 N、初始力不大于3 N且起始力差大于2 N时，采用15 mm/s快速下降参考；初始力严格大于3 N或起始力差不超过2 N时，从5→3 mm/s慢速段起步。途中实测力严格大于3 N时切换减速，以该次实际接触力为曲线起点；单次下降减速后不因力回落重新加速。为避免低力请求一直快速下降至目标，目标不大于3 N时也从慢速段起步，合法目标范围不变。2 N力差规则只在起始时判断。

目标达力优先请求停止，确认实际停稳后按目标的95%至目标加1 N闭区间接受；超出目标1 N的情况锁存，先停止，再沿+Z以5 mm/s回退10 mm，停稳后以3 mm/s补压。反馈可能一步跨过3 N接触阈值和目标，此时立即停止，不额外下降来补走减速段。速度仍受设备加减速和能力约束。没有总行程或运行时限，返回实际停止位姿，不回起点、不自动清零。

此共用策略同时影响独立下降入口，以及按、推、揉的外层达力准备。每条参考仍只推进SDK的8 ms距离，不按主机延迟放大步长；历史下发间隔约24 ms，15 mm/s参考速度不代表实测TCP速度。

反馈为阶段、实测力、请求速度和行程，结果以JSON输出，包含达力、停止确认、恢复需求及实际位姿有效性。Ctrl+C只取消本客户端的Goal，等待实际停止结果，不自动重发；客户端不执行上电或使能。

## 6. 按法

手法输入全部必填。以下按法示例为10 N，推、揉为5 N，均为60 s、50次/min；推法20 mm、0°，揉法半径10 mm，数值可直接修改。

三个入口均先自动达力，再执行手法，无需先单独调用下降模块。按法先下降到4 N并确认停稳，记录实测上点；从该位置继续下降到CLI的`maximum_force_n`并确认停稳，记录实测下点；返回上点，再执行原有周期按压。4 N上点仅用于按法准备，推、揉不增加此步骤。

```bash
ros2 run massage_task_client run_press \
  --maximum-force-n 10 \
  --duration-s 60 \
  --frequency-per-min 50
```

一次为实测上点→下点→上点；按法`maximum_force_n <= 4 N`在任何下降前拒绝，其他合法输入按原值使用，不固定为10 N。上点4 N的停稳接受范围为3.8—5 N，本示例下点10 N为9.5—11 N；还须确认两阶段位姿连续、实测上点高于下点且有效行程非零，不能仅凭力值验收。3 N阈值到4 N上点仅1 N余量，可能直接跨过减速区触发停止。空中接近行程不计入按压，准备过程不计次数。

10 N用于下点标定；后续仍是位置往返，实际峰值力和15 mm/s参考速度对应的实测速度尚需现场验证。接近、装卸载和结束抬升由其他流程处理。

## 7. 推法

```bash
ros2 run massage_task_client run_push \
  --maximum-force-n 5 \
  --duration-s 60 --frequency-per-min 50 \
  --stroke-mm 20 --direction-deg 0
```

一次只向指定方向推出。方向0°=机械臂+X、90°=+Y，范围0–359°。最大力度只用于外层达力准备，推进内部只执行轨迹；重复间自动回到本次准备后的起点，回程不计次数，最后一次不回程。

## 8. 揉法

```bash
ros2 run massage_task_client run_knead \
  --maximum-force-n 5 \
  --duration-s 60 --frequency-per-min 50 \
  --radius-mm 10
```

一次为顺时针外展2圈→最大半径揉动1圈→顺时针内收2圈，全程保持当前深度。

三种手法均按 `floor(频率 × 时间 / 60)` 计算完整次数，余下不足一个周期的时间只等待。准备与推法回程另外计时，结果报告准备耗时、总耗时和实际次数。性能不足时延长时间、完成原定次数，并报告原因。

## 9. 取消、停止与退出

客户端按Ctrl+C取消当前请求；也可在另一终端执行：

```bash
timeout --signal=INT --kill-after=1s 5s ros2 service call /massage_task/cancel_motion_flow std_srvs/srv/Trigger '{}'
timeout --signal=INT --kill-after=1s 5s ros2 service call /jaka_driver/stop_move std_srvs/srv/Trigger '{}'
```

逐条执行；第一条超时或失败后仍执行第二条，不用`&&`连接。Humble的`ros2 service call`
没有内置超时，服务不存在时会一直显示`waiting for service to become available...`，
此时请求尚未发出。外层`timeout`在5秒后中断该客户端，1秒内仍未退出则强制结束客户端，
不终止服务端，也不证明任务已取消或机器人已停稳。调用超时后须复核任务状态和停止回执。

在 `real_technique_modules_node` 中，第一条返回 `success=true` 表示取消已处理，
并永久关闭本次节点的新任务入口；第二条的成功响应可能仅表示停止请求已提交。
节点等待客户端收到并输出 Action 终态结果、工作线程收尾、取消之后的停止服务回执，以及新鲜的静止、
模式退出、控制权释放证据。满足条件后输出 `REAL_TECHNIQUE_MODULES_EXIT` 并正常退出，
销毁反馈对象及其本地异常锁存；驱动与 MoveGroup 继续运行。
停止失败、反馈无效/过期或任务仍报告 `recovery_required` 时，节点保持运行并保留失败信息。
停止复核不会清除执行期的异常锁存，也不自动退出接触或恢复原任务。

正常完成时不需要额外调用上述两条服务。节点使用正常执行的停止结果，并重新读取
结果接收之后的静止、模式退出和全局控制权释放证据，确认后退出。
Ctrl+C仍只取消当前Goal并等待结果，不会代替用户调用 `/jaka_driver/stop_move`。
任务正常退出后，`/massage_task/cancel_motion_flow` 服务随之消失；仍在等待服务的旧取消客户端
可能在下次任务节点启动时发送迟到请求，启动下一次任务前应先结束这些旧客户端。

下一次按摩直接再次执行所需的 `run_press`、`run_push`、`run_knead` 或
`run_descend_to_force` 命令，自动创建新的任务节点，不继续原任务。
客户端中断、通信异常或退出确认超时不强杀任务节点，也不重发Goal；保留节点及诊断。
启动就绪等待预算为30秒，单次会话服务响应为5秒，结果后退出等待为10秒；这些超时只报告
通信或退出未确认，不作为停稳证据。超时后若节点仍运行，新命令会拒绝复用。

停止确认复用 `NativeForceControl` 的只读停止回执和全局控制权证据；部署时须使用共同重建的
驱动与任务节点。隔离验证不重启当前运行系统。

完成外层退出接触、确认停稳后，依次执行，每条成功后继续：

```bash
ros2 service call /jaka_driver/disable_robot std_srvs/srv/Trigger '{}'
ros2 service call /jaka_driver/power_off std_srvs/srv/Trigger '{}'
ros2 service call /jaka_driver/logout std_srvs/srv/Trigger '{}'
```

最后在终端1按Ctrl+C关闭系统。

## 10. 离线校验

```bash
./scripts/real-colcon-test.sh
```

将手法命令中的 `run_press`、`run_push`、`run_knead` 换为对应的 `plan_press`、`plan_push`、`plan_knead`，可查看离线参数与次数说明。

[模块接口与拼接](docs/reviews/2026-10-24-real-techniques/06-implementation-contract.md) · [达力融合与验证记录](docs/reviews/2026-10-24-real-techniques/15-force-preparation-integration.md) · [客户端说明](src/massage_task_client/README.md)。

<details>
<summary>旧入口历史资料</summary>

# Zomassage_jaka

当前上电脚本要求 `ROS_DOMAIN_ID=66`，所有终端保持一致。

配置文件位于 `src/massage_bringup/config/`，启动前填写：

| 文件 | 内容 |
|---|---|
| `real_ptp.yaml` | 控制柜IP、工具/TCP |
| `motion_flow.yaml` | 通路确认、`flow_ready_joint_positions`六关节预备位，单位rad |
| `contact_defaults.yaml` | 默认目标力1 N、按法上点阈值0.5 N，配置参数，后面再改 |
| `contact_geometry.yaml` | 三手法可改上界、运动示例值，以及零偏和补偿确认 |
| `driver_feedback.yaml` | 传感器健康状态码 |

按MBS表设置的可改工程上界：按法目标力50 N；推法行程500 mm；揉法目标力25 N、最大半径50 mm。推/揉每次请求总运行时间不超过300 s，现场profile更严格时按profile限制。默认目标力1 N。[参数来源与换算](docs/architecture/technique-parameter-limits.md)。

回程速度上限5 mm/s、加速度上限100 mm/s²、采样0.02 s、按法最大下行2 mm等已填写为工程示例，可直接修改 `contact_geometry.yaml`；它们不是MBS表给出的参数。实际运动速度与加速度按频率、行程或半径自动计算，仍受当前有效profile和控制器上限约束。

`native_world_wrench_confirmed`：`true`启用世界坐标系TCP力的转换输出，`false`关闭这一路输出；原始力数据仍读取。驱动会核对传感器坐标、参考点和TCP后再发布 `/jaka_driver/wrench_world_tcp`。

`press_force_profile_file` 是接触参数YAML的绝对路径。项目根目录下用以下命令列出配置、查看指定文件的完整路径：

```bash
ls src/massage_bringup/config/press_force_profile*.yaml
realpath src/massage_bringup/config/press_force_profile.template.yaml
```

启动示例使用模板路径；模板未填写时，节点可启动，接触动作会被拒绝。填写现场profile后修改文件名。现有 `press_force_profile.uniform_200ms_20261019.yaml` 是历史10 N配置，与当前默认1 N不匹配。



首次使用，在项目根目录安装依赖并构建：

```bash
./scripts/native-install-deps.sh
./scripts/native-colcon-build.sh
```

更新源码后，先关闭系统，再重新构建；启动终端重新加载环境后再运行launch。已有 `install/` 不代表已安装最新代码。

每个操作终端加载环境：

```bash
source scripts/native-env.bash
export ROS_DOMAIN_ID=66 ROS_LOCALHOST_ONLY=0
```


下面命令中的数值均可修改：频率次/min、运行时间s、目标力N、半径/行程mm。程序处理次数、速度、按法模式及任务ID。

## 2. 连接机械臂并启动系统（终端1）

```bash
ros2 launch massage_bringup technique_task_real.launch.py \
  start_real_system:=true enable_native_force_backend:=true enable_guarded_press_backend:=true \
  native_world_wrench_confirmed:=true \
  press_force_profile_file:="$(realpath src/massage_bringup/config/press_force_profile.template.yaml)"
```

看到 `TECHNIQUE_TASK_REAL_READY` 后，在终端2检查回位服务：

```bash
ros2 service list | grep -E '/massage_task/(return_to_initial|return_to_ready|initial_to_ready)'
```

应列出三个服务后再继续。已有系统时用 `start_real_system:=false`，已有driver需启用 `guarded_position_enabled`。


## 3. 上电、使能（终端2）

```bash
python3 scripts/real_enable_robot.py
```

脚本依次登录、上电，等待1秒后使能。成功后观察机器人状态；另开终端加载第1步环境后执行：

```bash
ros2 topic echo /jaka_driver/robot_states
```

## 4. 从当前位置返回初始位

```bash
ros2 service call /massage_task/return_to_initial std_srvs/srv/Trigger '{}'
```

## 5. 从当前位置返回预备位

```bash
ros2 service call /massage_task/return_to_ready std_srvs/srv/Trigger '{}'
```

依次经过初始位、预备位。已在初始位时可直接调用：

```bash
ros2 service call /massage_task/initial_to_ready std_srvs/srv/Trigger '{}'
```

## 6. 单次按法

```bash
ros2 run massage_task_client run_technique press \
  --frequency-per-min 6 --duration-s 10 --force-n 1.0
```

从当前无接触起点p0沿world -Z下降：力>0.5 N记上点，达到目标力记下点并返回上点；随后在两点间往返。首次往返计1次，全部结束后单独回p0退出。

上例执行1次。只需修改频率、运行时间和目标力；`--force-n 0`读取配置默认值。反馈显示阶段、完成次数、耗时和实测峰值力。

## 7. 单次推法

```bash
ros2 run massage_task_client run_technique push \
  --frequency-per-min 2 --duration-s 30 --stroke-mm 20 --force-n 1.0
```

上例单向推行1次、行程20 mm，最后卸力抬升，停在终点上方。方向由 `tangent` 配置；重复时自动卸力、返回并重新加载，这些步骤计入动作节拍。

## 8. 单次揉法

```bash
ros2 run massage_task_client run_technique knead \
  --frequency-per-min 2 --duration-s 30 --radius-mm 1 --force-n 1.0
```

上例执行1次完整外展、内收螺旋，最大半径1 mm，最后统一卸力抬升；圈数和旋向由 `spiral_turns/spiral_clockwise` 配置。

完整次数为 `floor(频率 × 运行时间 / 60)`，不足一个周期时拒绝。原定完整次数保持不变；速度、加速度达到有效上限或实际执行跟不上时，降低频率并延长时间，不追赶节拍。反馈显示计划频率、速度、加速度和限幅原因，结果显示原定/完成次数、请求/实际时长及实际平均完成率。原窗口余时持续监测，不启动半次动作。

按法从首次学习起按行程预算规划，学到上下点后按实测距离调整往返参数；按法、揉法的最终退出另计耗时，揉法首次加载也另计。延时仍受独立任务/会话预算约束，取消、通信及传感器故障按第11步处理。力是目标值，超过目标本身不触发停止，后续微调控制另行接入。

设备规格和当前软件限值的区别见[运动能力核对](docs/reference/jaka-s5-motion-capabilities.md)。设备峰值不作为人体接触默认速度。

## 9. 自定义完整流程

启动终端1时加 `enable_whole_task_preplanning:=true`。下面先检查完整请求：

```bash
ros2 run massage_task_client manual_task_client \
  --environment real --contact --task-id "flow_$(date +%s%N)" --revision 1 \
  --current-segment "p,press,0.30,0.00,0.30,6,30,1.0" \
  --current-segment "t,push,0.30,0.00,0.30,2,60,1.0,20" \
  --current-segment "r,knead,0.30,0.00,0.30,2,60,1.0,1" \
  --dry-run
```

按 `--current-segment` 的排列顺序执行。字段为 `名称,手法,x,y,z,频率,运行时间,目标力[,尺寸]`；位置为world坐标、m，尺寸在推法为行程、揉法为半径，按法不填。上例分别3、2、2次。修改工作点、顺序和参数后，将 `--dry-run` 换为 `--execute --confirm-real-execution --cancel-on-interrupt` 提交。

系统统一检查参数、展开动作并预规划衔接；接触、达力转折和退出在执行时读取力反馈。进度包含段、周期和阶段，失败后停止后续段。

## 10. 沿指定Z轴下降到目标力

```bash
ros2 action send_goal /massage_task/approach_until_force massage_msgs/action/ApproachUntilForce \
  "{task_id: z_$(date +%s%N), revision: 1, motion_frame: 'world', z_direction: -1, target_force_n: 0.0, speed_mm_s: 1.0, maximum_distance_mm: 2.0, timeout_s: 15.0, force_sign: 1, tolerance_n: 0.1, stable_duration_s: 0.3}" --feedback
```

`motion_frame`可选 `world` 或 `tool`；`z_direction`为运动方向±1，`force_sign`为力投影方向±1。目标力来自补偿后world力在指定Z轴上的有符号投影，容差N、稳定时间s；其余参数为速度mm/s、最大行程mm、超时s。先在 `force_approach.*` 配置零偏、补偿、工具与参考点确认。

达力后停止，按第11步的Z恢复命令回撤。

## 11. 查询、取消、停止和恢复

简短手法客户端运行时按Ctrl+C请求取消，也可在另一终端执行下面命令。

```bash
# Query task state
ros2 service call /massage_task/get_technique_task_state massage_msgs/srv/GetTechniqueTaskState '{}'
# Cancel the active motion flow
ros2 service call /massage_task/cancel_motion_flow std_srvs/srv/Trigger '{}'
# Stop robot motion
ros2 service call /jaka_driver/stop_move std_srvs/srv/Trigger '{}'
```

手法失败或取消后，先查询原任务和控制身份：

```bash
ros2 service call /massage_task/get_current_contact_recovery std_srvs/srv/Trigger '{}'
```

下面是按法恢复示例，将 `press_example`、版本和 `position_guard_example` 改为查询结果。推/揉恢复时将 `control_kind`改为0、填写 `force_session_id`，并将 `position_guard_id`设为空字符串。

```bash
ros2 action send_goal /massage_task/recover_current_contact massage_msgs/action/RecoverPressContact \
  "{recovery_id: recover_$(date +%s%N), task_id: 'press_example', expected_revision: 1, control_kind: 1, force_session_id: '', position_guard_id: 'position_guard_example', execute: true, parameters_confirmed: true, communication_probe: false}" --feedback
```

Z下降使用自己的回撤入口，将 `z_example` 和版本改为原任务值：

```bash
ros2 action send_goal /massage_task/recover_force_approach massage_msgs/action/RecoverForceApproach \
  "{task_id: 'z_example', revision: 1, recovery_id: recover_z_$(date +%s%N)}" --feedback
```

恢复成功、状态正常后，再执行回位或下一动作。异常原因查看Action反馈。

## 12. 下使能、断电、退出

完成退出接触、停止运动后，依次执行：

```bash
ros2 service call /jaka_driver/disable_robot std_srvs/srv/Trigger '{}'
ros2 service call /jaka_driver/power_off std_srvs/srv/Trigger '{}'
ros2 service call /jaka_driver/logout std_srvs/srv/Trigger '{}'
```

每条成功后继续，最后在终端1按Ctrl+C关闭系统。

## 项目结构

```text
src/
  jaka_driver/          SDK communication and state
  massage_motion/       Motion planning and execution
  massage_jaka/         Robot control adapters
  massage_task/         Techniques, workflows and recovery
  massage_task_client/  Command-line clients
  massage_msgs/         Actions, services and messages
  massage_bringup/      Launch files and configuration
  massage_description/  Robot and tool models
  jaka_s5_moveit_config/ MoveIt configuration
  massage_mujoco/       MuJoCo simulation
scripts/                Dependency, build and test scripts
```

## 测试

```bash
./scripts/native-colcon-test.sh
```

客户端参数见[客户端说明](src/massage_task_client/README.md)，接口字段见[src/massage_msgs](src/massage_msgs)。上机操作命令尚未进行真机验证。

</details>


## 源码快照与外部依赖

本分支的本机来源版本为 `db53667f9723c7e89640e311002b367f0029afda plus working-tree changes`。
仓库保存工程源码与测试。JAKA 厂商 SDK、真机日志、部署归档、本机工具链和构建产物单独保存。

真机构建需从授权渠道准备匹配的 JAKA SDK，并通过 CMake 的 JAKA_SDK_ROOT 指向对应输入。请参考 src/jaka_driver/cmake/JakaSdk.cmake 的版本、文件布局和哈希校验。配置中的现场地址已换成文档示例地址，连接前请自行配置。
