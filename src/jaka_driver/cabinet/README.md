# 柜内整表执行

本目录是 `jaka_driver` 内的独立 C++17 目标。上位机保留 ROS 和 MoveIt；柜内不需要 ROS。
正式执行只索引内存点表，以 `servo_p(ABS, 1)` 提交参考。接触准备复用现有
`ForceDescentRunner` / `DescentForcePolicy`，允许按反馈生成准备阶段的参考。
力坐标转换复用 `native_force_geometry.hpp`。

## 构建与打包（均在本工程内）

```bash
cmake -S src/jaka_driver/cabinet -B build-cabinet-standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build-cabinet-standalone -j2
ctest --test-dir build-cabinet-standalone --output-on-failure
python3 scripts/package_cabinet_executor.py
```

默认沿用工程的 `JAKA_SDK_VERSION=2.3.1-beta3` 及匹配的 SDK 包，不自动降级。
生成 `build-cabinet-evidence/package/JakaMassageExecutor.tar.gz`，包括入口、可执行文件、
未修改的 SDK/JSON 库、配置和运行库版本要求。2026-11-10 已在本机上传解包接口验证
gzip 包通过、未压缩 tar 返回 HTTP 500；未执行确认安装、服务启动或运动，
未验证机柜上的安装布局或 glibc/libstdc++ 兼容性。源码 `config.ini` 打包为
`JakaMassageExecutor_config.ini`，与官方 SDK 示例的 `<应用名>_config.ini` 命名一致；
使用 AddOnInfo / convention 2.0 / languageType=python / type=2 服务描述。
本程序为后台服务，未提供 UI，不使用 type=3。当前机柜以
0x0F0124 明确拒绝 python3；入口只使用 Python 2.7/3 共用的 os 接口，不依赖 pathlib。
使用真正 gzip 压缩的 `.tar.gz`，
不能将未压缩 tar 只改后缀后上传。官方应用说明写 `.tar`，本机接口实测要求有差异。

先填写 `src/massage_bringup/config/cabinet_execution.yaml`，再重新打包。null 表示尚未配置，
不会转换成零力或推测值。`maximum_force_n` 仍只用于接触标定，不用作恒力目标：

- `maximum_wrench`：世界坐标六轴停止上限，N/Nm；所有阶段均检查。
- `maximum_sensor_wrench`：推、揉的传感器坐标软限位，独立于世界坐标上限；退出后恢复。
- `maximum_displacement_mm`：相对本次入口的法向位移界限。
- `maximum_reference_lead_mm`：参考相对实测的最大超前；恒力时只检查切向超前。
- `acceleration_mm_s2`：准备阶段沿用的参考加速度约束；应与上位机已有设备约束一致。
- 推、揉还需填写固定 `target_force_n`、`native_force_sign`（仅 -1/+1）、`damping`、`compliance_speed_mm_s` 和
  `approach_speed_mm_s`。压力大小与 SDK 目标符号分开；现有工程记录为世界 -Z 按下、
  受压 world Fz 为正、SDK 原生目标为负。新配置不自动读取旧实验 profile。上位机规划会读取当前速度上限和配置中的力控速度上界。
- `fixed_delay_s` 默认 0，只对齐分析时间轴，不改变运动点或力反馈。

安装操作留待真机阶段：机器人下使能后，在 Coboπ“应用→导入”选择安装包、确认安装，
ON/OFF 管理服务。入口使用 `exec`，服务捕获 SIGINT/SIGTERM 请求停止、退出伺服、关闭力控
并恢复配置；服务退出不等于机械臂已物理停止，仍需读回确认。入口不调用上电或使能。
机柜回环 SDK 地址为 127.0.0.1，服务端口为 39001；均通过程序位置参数传入。
本轮没有执行这些安装、启动或运动步骤。

## 上位机入口

柜内服务可用后，上位机使用 `cabinet_system.launch.py` 启动 ROS 代理、模型发布和 MoveIt。
它不启动原生产驱动、不调用 SDK 登录/上电/使能助手。ROS 代理本身不链接 SDK。
现有 `run_press/run_push/run_knead/run_descend_to_force` CLI 参数和结果结构保持原样。
`real_techniques.launch.py` 默认 `execution_location:=cabinet`；`host` 明确选择原入口，
其他现有 launch 维持原用途。两个系统入口不能同时运行，不作自动回退或接管。

柜内模式代理本链路实际消费的 STATE、下降、单段准备 LIN、停止、速度查询及整表 Action。
`NativeForceControl` 的其他写命令明确返回不支持，力控启停由整次任务持有；原 host 模式
保留其他既有业务入口。正式任务中不调用准备 LIN，不通过 ROS 逐点供给。

## 点表、时间和结果

点表是工程自定义格式，不依赖厂家轨迹文件播放 API。每点为 6 个 mm/rad 笛卡尔参考、
阶段及次数边界；时间为 `index * 8 ms`。全部规划、FK、8 ms 采样、速度/加速度检查和
必要的时间延长均在上传前完成。按法保留累计周期与上点等待；推法回程提前展开，最后
一次无回程；不足一个周期的等待也在点表中。

TCP 使用有长度前缀的 JSON，一条长连接、一个活动任务。完整加载后才允许 START；
取消按任务身份处理。断线、连接超时或取消只停止，不在重连后继续或重放。网络接收
超时为 2 s；正常代理持续查询状态。SDK 操作只有一个线程，日志在独立线程写入，
不会在周期内读取文件、打印逐点日志或规划。

绝对时钟安排周期；SDK 阻塞时间计入周期，不在调用后再次固定睡 8 ms。每个绝对周期最多提交一点，不按欠账循环
补发、不跳点；落后达到一个完整周期则停止。8 ms SDK 调用和 33 ms 超期均有
mock 测试，真实 SDK 的调用耗时与机柜调度仍未测量。

“已提交点数”不是“实际执行点数”。次数/阶段边界由实测位置确认；恒力模式只将切向
位置作为轨迹跟随条件，法向偏移单独限制。无可信执行索引时不生成执行确认索引。

STATE 的 `feedback_source=cabinet_sdk_proxy` 与直接 SDK 来源区分。代理利用柜内
请求接收和读取时刻，映射保守的上位机观测时间窗口，不假定两台机器时钟同步。
原始柜内单调时钟读数保留在 `logs/last-execution.jsonl` 与 `logs/last-result.json`；不称为传感器采样时间。

```bash
python3 scripts/analyze_cabinet_trace.py 本工程内的轨迹记录.jsonl
# 在有测量依据后离线比较固定延迟；不改变任何运动
python3 scripts/analyze_cabinet_trace.py 本工程内的轨迹记录.jsonl --delay-ms 16
```

结果分别保留停止、力控关闭、配置恢复、控制权释放及恢复义务；不自动抬升，也不把
“力控关闭”当成“已经卸力或脱离”。厂家 SDK 实际定周期、推揉恒力效果和机柜安装均未实测。


## 2026-11-10：安装登记失败的明确原因与修正

从机柜只读导出的 `log/log/addon.log` 已确认：本次解压成功，安装管理器在登记回写配置时抛出 `NoOptionError: No option u'portal' in section: u'AddOnInfo'`，随后删除安装目录并撤销登记。故此前异步回执的 0 仅表示受理；type 修正本身没有解决该错误。原始日志：[addon.log](/home/robot/jaka_zomassage/build-cabinet-evidence/upload-diagnosis/type2-followup-20261110-164310/addon.log:4134)。

配置现显式包含 `portal = 10008` 初值，保留 `convention=2.0 / languageType=python / type=2 / serviceenabled=0`。官方旧版配置说明称此端口由控制器自动分配，但本机回写实现不能接受整个键缺失。10008 是 AddOn 管理元数据初值，不是固定端口约定；实际由安装器分配并回写。本程序 TCP 服务仍使用 39001，本轮不改变它，也不启动服务。

安装脚本在网络写入前检查 portal 字段。按 Ctrl+C 后返回 130、保存证据并说明仅中断本地监测，不会向机柜发送取消安装请求。新包尚未安装验证；若后续再失败，应先读取 AddOn 管理器日志，不能用正常机器人反馈或 Web 请求日志替代安装结果。
