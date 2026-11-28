# massage_task_client 实机模块入口

当前入口为`run_press`、`run_push`、`run_knead`，分别只有3、5、4项必填输入，名称和单位见[项目当前操作说明](../../README.md)。`plan_press`、`plan_push`、`plan_knead`使用完全相同的输入，仅做离线合同/几何说明，不初始化ROS。

三个入口均由外层先调用下降达力模块。`maximum_force_n`在按/揉中用于建立实测深度；推法仅在外层达力准备使用，推进内部保留该输入而不力控。按法先达4 N并确认停稳记录上点，再从该位置达CLI指定最大力并确认停稳记录下点，返回上点后开始位置往返。按法最大力必须大于4 N，在任何下降前校验，不改写合法请求；推、揉不新增4 N上点步骤。推法重复间由外层回原起点，回程不计次数。准备、回程另计耗时，不新增CLI输入。

本次按法使用`--maximum-force-n 10 --duration-s 60 --frequency-per-min 50`：10 N用于下点标定，4 N上点与10 N下点的停稳接受范围分别为3.8—5 N、9.5—11 N，还须验证实际位置顺序和非零行程。共用下降策略的接触判断为严格大于3 N，快速参考为15 mm/s；目标不大于3 N时从慢速段起步以兼容低力请求。每条参考仍推进8 ms距离，历史约24 ms下发间隔不放大步长；后续位置往返的实际峰值力及参考速度对应的实测速度尚需现场验证。

客户端打印自动生成的Goal UUID，等待真实接受/结果；Ctrl+C取消当前Goal。接受延迟时保留原UUID等待，不重新提交。结果明确力字段角色、原定/完成次数、请求/实际时间、限值原因和控制责任；输入缺失、未知字段、非有限数及不合法方向均拒绝。

使用`source scripts/real-env.bash`与同一`install-real`。三个手法入口及`run_descend_to_force`各自自动启动一次`real_technique_modules_node`，等待本次就绪后只提交一个Goal；不复用已运行的任务节点。正常结果交付、停稳及收尾确认后退出该任务节点，下一条命令重新创建；driver和MoveGroup常驻。显式取消仍依次调用原`cancel_motion_flow`和`stop_move`两条Trigger服务。停止、通信或恢复未确认时保留任务节点并拒绝后续接管，不强杀、不自动重发。

取消、停止命令使用[项目操作说明第9节](../../README.md#9-取消停止与退出)的有限等待方式；第一条超时或失败后仍执行第二条，不用`&&`连接。任务退出后取消服务随之消失，直接使用`ros2 service call`会等待服务重新出现；结束旧等待客户端后再启动下一任务。客户端超时不证明取消或停稳，`stop_move`也不负责关闭常驻driver和MoveGroup进程。

任务模型和配置沿用`real_techniques.launch.py`且固定`start_real_system:=false`；自定义参数通过`JAKA_TASK_DEVICE_PARAMETERS_FILE`指定同一份设备参数文件。不要预先启动旧的常驻任务节点，也不能用下列旧current/恒力节点代替。退出码0成功且任务进程正常退出、1失败/通信或退出异常、2输入错误、130取消；取消退出码本身不证明物理恢复。

<details>
<summary>旧客户端历史资料（原文保留，参数默认值不适用于当前三个入口）</summary>

# massage_task_client 人工请求入口

更新：2026-10-23。客户端向常驻任务 Action 提交请求。完整启动与操作顺序见[项目操作说明](../../README.md)。

## 当前位置按、推、揉

单独调用使用简短入口，自动生成任务ID、版本和按法模式：

```bash
ros2 run massage_task_client run_technique press --frequency-per-min 6 --duration-s 10 --force-n 1
ros2 run massage_task_client run_technique push --frequency-per-min 2 --duration-s 30 --stroke-mm 20 --force-n 1
ros2 run massage_task_client run_technique knead --frequency-per-min 2 --duration-s 30 --radius-mm 1 --force-n 1
```

参数只包括频率（次/min）、总运行时间（s）、目标力（N）及相应尺寸（mm）。`--force-n 0`读取配置默认值；加 `--dry-run` 打印请求，不启动ROS。Ctrl+C请求取消；输出阶段、完成次数、请求/实际耗时和峰值力。速度与加速度按频率和几何自动计算；达到有效上限时降频、保留完整次数并延长执行时间。完整流程客户端的结果等待预算覆盖服务器允许的延长窗口。此简短客户端退出码为0成功、1失败或通信结果未知、2输入错误、130取消。

客户端在 `$XDG_STATE_HOME/Zomassage_jaka/`（默认 `~/.local/state/Zomassage_jaka/`）保存身份和递增版本，重复调用不会持续占用新的服务端身份名额；dry-run不写入状态。

完整流程使用 `manual_task_client --environment real --contact`。每个work_point为world坐标下的无接触入口TCP位置，按声明顺序执行：

```text
--current-segment ID,TECHNIQUE,X,Y,Z,FREQUENCY_PER_MIN,RUN_SECONDS,FORCE_N[,SIZE_MM]
```

| 字段 | 含义 |
|---|---|
| TECHNIQUE | press、push 或 knead |
| X,Y,Z | world 坐标，m；客户端不制造测量时戳或有效期 |
| FREQUENCY_PER_MIN | 完整动作的频率，次/min；一次按法为往返，一次推法为向外推，一次揉法为完整外展内收 |
| RUN_SECONDS | 总运行时间s，完整次数自动取floor(频率×时间/60)，性能不足时保持次数并延长实际时间；最后余时监测等待；请求至少容纳一次动作 |
| FORCE_N | N，非负有限数；0保留为“由服务端解析唯一配置默认值”，不是实际目标0N |
| SIZE_MM | 推法行程、揉法最大半径，mm；按法不填 |

先检查离线草稿，例如：

```bash
ros2 run massage_task_client manual_task_client \
  --environment real --contact --task-id current_draft --revision 1 \
  --current-segment "p,press,0.3,0.0,0.3,6,30,1" \
  --current-segment "t,push,0.3,0.0,0.3,2,60,1,20" \
  --current-segment "r,knead,0.3,0.0,0.3,2,60,1,1" \
  --dry-run
```

增加同格式 `--current-segment` 可组合三种手法。`--dry-run` 不初始化 ROS、不发送请求，不检查可达性、碰撞或现场状态；草稿输出保持 CONTACT 模式及 `execute=false`、`parameters_confirmed=false`，不会伪造执行授权。真正发送须将 `--dry-run` 替换为 `--execute --confirm-real-execution`；实际发送函数始终重新执行严格授权校验，离线校验结果不能解锁它。

新 current、旧无接触 `--cycle-segment`、旧单段受力 `--press-force-segment` 分别组任务，不能混用。current的 `repetitions` 固定1，由频率和总时间计算次数；所有段总次数最多256，现场profile可更小。揉法使用变化半径的外展—内收参考，旋向连续。

新消息使用 `frequency_per_min/run_duration_s/force_n`，推法加 `stroke_mm`，揉法加 `radius_mm`；旧 `cycles/duration_s/speed_mm_s/press_mode` 保持0。服务端统一换算并安排绝对节拍，提前完成时监测等待，超时不追赶下一轮。推法加载、卸载和重复回程计入节拍；按/揉最终退出及揉法首次加载另计耗时。目标力不是超目标停机阈值。

开启服务端 `enable_whole_task_preplanning:=true` 后，首条运动前统一检查整套动作、名义几何和衔接路线；接触建立、实际出口、卸力和脱离仍需运行时反馈。现场独立预备位缺失、停止/恢复责任未知时拒绝后续动作，不能用普通回位代替接触释放。

## 保留的旧入口

旧无接触几何使用 `--cycle-segment ID,TECHNIQUE,X,Y,Z,CYCLES[,HOLD_SECONDS]`，world坐标为m，每段1..20周期，总量不超过256、最多64段，`repetitions=1`。第七字段仅旧按法可用，范围0..5s，缺省0。多个选项按输入顺序组合；待执行段更新使用 `--update-index N --update-cycle-segment SPEC`。默认仿真，只规划不发送运动；`--execute`请求执行，real环境另需 `--confirm-real-execution`。具体物理参数及默认几何以当前源码和请求打印值为准。

旧推法按完成的有效推行计数；段内局部返回不计为推行。旧按/揉可能在底层完整手法 Goal 成功后才报告全部周期完成，不从经过时间推算中间进度。这些旧几何动作不等于新 current 的恒力完整周期。

旧单段受力按法保留 `--contact --force-profile ID --force-profile-revision N --press-force-segment ID,X,Y,Z,FORCE_N,CYCLES,HOLD_SECONDS`；该旧入口仍限制一个显式力控按法段及冻结 profile。它与 current 的服务端 profile 配置及恢复身份分别管理。

`--segment`、`--update-segment` 已退役，直接报迁移错误；旧末尾数字曾代表整段重复，不能仅替换选项名就宣称运动等价。历史事实见[仓库审计](../../docs/diagnostics/REPOSITORY_REVIEW_20261020.md)与[修复记录](../../docs/diagnostics/REPOSITORY_FIXES_20261020.md)，力反馈证据边界见[力链审计](../../docs/diagnostics/FORCE_CHAIN_BASELINE_AUDIT_20261020.md)。这些历史文件不是当前启动指令。

## 发送、取消与会话

真正发送的 real 请求要求 `ROS_DOMAIN_ID=66`、`ROS_LOCALHOST_ONLY=0`，并核对任务 Action 和更新/状态服务均由唯一的 `technique_task_real_node` 提供。客户端生成工作点版本1及人工来源，但不附带测量时戳或有效期；方向为world +Z外法向、+Y切向，不能自动证明坐标新鲜、无接触或人体状态。

`--cancel-after` 为0..86400s有限数，从 Goal 接受时计时；也可使用 `--cancel-on-interrupt`。接受取消只表示意图或请求已传播，停稳、关模式、卸力、脱离及配置恢复须分别确认。超时或通信结果 UNKNOWN 不自动重发，不发普通回位解除责任。

常驻 `--session` 重用同一客户端，区分可接新任务、UNKNOWN和接触恢复责任。恢复需绑定原 task/revision/force-session，使用新的 recovery_id；仅明确成功的停止、卸力、脱离和配置恢复终态允许继续，查询或迟到回复不能解除UNKNOWN。新current恢复与旧press恢复入口以[根操作说明](../../README.md)为准，不互换身份。

退出码：0成功；2输入/端点/通信异常；3任务拒绝、失败或取消；4任务成功但更新未接受或接触恢复未完成；5任务成功但取消未接受。常驻会话另打印 `command_exit`、`state_unknown`、`recovery_required` 和探测统计。

隔离的软件服务替身与CLI测试见[测试说明](test/README.md)。默认关闭的力控集成夹具、DDS候选均不自动进入正式运行；不要把测试域或仿真坐标用于真实执行。

旧10字段current格式仍兼容：`ID,TECHNIQUE,X,Y,Z,CYCLES,FORCE_N,DURATION_S,SPEED_MM_S,RADIUS_MM`，旧按法须另传 `--press-mode force-round-trip`；其DURATION_S为单次往返预算，推/揉为单次有效动作时间。不能与新频率字段混填。两种格式均保留>0.5N记上点、达目标记下点并立即返回的按法定义。

当前位置接触手法的恢复使用根README第11步的 `/get_current_contact_recovery` 和 `/recover_current_contact`，复制 `control_kind` 及对应原始身份；旧 `--recover-contact --force-session` 只用于旧原生恒力接口。若使用 `--session` 持久CLI，新位置按法失败可能在本地保留 UNKNOWN，独立恢复成功后须退出并新开CLI会话；不重启driver或任务server来清除物理责任。

</details>
