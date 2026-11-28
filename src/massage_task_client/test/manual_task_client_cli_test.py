#!/usr/bin/env python3
"""检查人工入口的离线请求校验和真机模式门禁。"""

import os
import subprocess
import sys


client = sys.argv[1]
segment = "point_a,press,0.1,0.2,0.3,1"
test_domain = os.environ.get("ROS_DOMAIN_ID")
if not test_domain or test_domain == "66" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise RuntimeError("CLI test requires an isolated non-real ROS domain")


def check(arguments, expected_code, expected_text, domain=None, localhost="1"):
    environment = os.environ.copy()
    environment["ROS_DOMAIN_ID"] = domain or test_domain
    environment["ROS_LOCALHOST_ONLY"] = localhost
    result = subprocess.run(
        [client, *arguments], env=environment, capture_output=True,
        text=True, timeout=10, check=False)
    output = result.stdout + result.stderr
    if result.returncode != expected_code or expected_text not in output:
        raise AssertionError((arguments, result.returncode, output))
    return output


check(["--cycle-segment", segment, "--dry-run"], 0, "offline dry-run")
cycle_output = check([
    "--cycle-segment", "push_1,push,0.1,0.2,0.3,3",
    "--cycle-segment", "press_1,press,0.1,0.2,0.3,4",
    "--cycle-segment", "knead_1,knead,0.1,0.2,0.3,5",
    "--dry-run",
], 0, "offline dry-run")
for expected in ("push_1 technique=push", "repetitions=1 cycles=3 total_cycles=3",
                 "repetitions=1 cycles=4 total_cycles=4",
                 "repetitions=1 cycles=5 total_cycles=5"):
    if expected not in cycle_output:
        raise AssertionError((expected, cycle_output))
check(["--cycle-segment", "point_a,press,0.1,0.2,0.3,21", "--dry-run"],
      2, "周期")
# 旧入口必须在离线解析阶段拒绝，不能把整段重复静默转换为段内周期。
for count in ("1", "3"):
    check(["--segment", "point_a,press,0.1,0.2,0.3," + count, "--dry-run"],
          2, "--segment has been retired; use --cycle-segment")
check(["--cycle-segment", segment, "--update-segment", segment, "--dry-run"],
      2, "--update-segment has been retired; use --update-cycle-segment")
profile_output = check([
    "--environment", "real", "--dry-run",
    "--cycle-segment", "push_1,push,0.1,0.2,0.3,1",
    "--cycle-segment", "press_1,press,0.1,0.2,0.3,1",
    "--cycle-segment", "knead_1,knead,0.1,0.2,0.3,1",
], 0, "offline dry-run")
for expected in (
        "push_1 technique=push length=80.000mm speed=112.702mm/s max=500.000mm/s",
        "press_1 technique=press stroke=4.000mm speed=8.000mm/s max=50.000mm/s",
        "knead_1 technique=knead radius=12.500mm peak=50.000mm/s ramp=0.200s total_distance=78.540mm total_duration=1.771s max=500.000mm/s profile_version=2 action=continuous_1_circles ramps=first_start,last_end",
):
    if expected not in profile_output:
        raise AssertionError((expected, profile_output))
check(["--environment", "real", "--cycle-segment", segment, "--dry-run"],
      0, "offline dry-run")
check(["--environment", "real", "--execute", "--cycle-segment", segment,
       "--dry-run"], 2, "requires --confirm-real-execution")
check(["--environment", "real", "--execute", "--confirm-real-execution",
       "--cycle-segment", segment, "--dry-run"], 0, "offline dry-run")
check(["--confirm-real-execution", "--execute", "--cycle-segment", segment,
       "--dry-run"], 2, "requires real --execute")
check(["--environment", "real", "--cycle-segment", segment], 2,
      "ROS_DOMAIN_ID=66 and ROS_LOCALHOST_ONLY=0")
check(["--cycle-segment", segment], 2, "non-66 ROS_DOMAIN_ID", domain="66")
check(["--cycle-segment", segment], 2, "invalid ROS_DOMAIN_ID", domain="invalid")
check(["--cycle-segment", segment], 2, "non-66 ROS_DOMAIN_ID", domain="0")
check(["--cycle-segment", "point_a,press,0.1,0.2,0.3,4294967297",
       "--dry-run"], 2, "cycles exceed")
check(["--cycle-segment", segment, "--update-cycle-segment",
       "point_b,invalid,0.1,0.2,0.3,1", "--dry-run"],
      2, "technique must be push, press, or knead")
check(["--query-state", "--update-cycle-segment", segment],
      2, "query-state cannot be combined with an update")

session = subprocess.run([client, "--session", "--environment", "simulation"],
    input="--bad-option\n--environment real --cycle-segment " + segment +
          " --dry-run\n--cycle-segment " + segment + " --dry-run\nquit\n",
    env=os.environ.copy(), capture_output=True, text=True, timeout=10)
if session.returncode != 0 or session.stdout.count("session command_exit=2") != 2 or \
        "session command_exit=0 state_unknown=false" not in session.stdout or \
        "session environment cannot change" not in session.stderr:
    raise AssertionError((session.returncode, session.stdout, session.stderr))
check(["--session", "--execute", "--cycle-segment", segment], 2, "startup accepts environment and knead defaults")

for hold in ("0", "2", "2.5", "5"):
    check(["--cycle-segment", "p,press,0.1,0.2,0.3,20," + hold, "--dry-run"], 0, "hold=" + format(float(hold), ".3f") + "s")
for hold in ("-1", "5.01", "nan", "inf"):
    check(["--cycle-segment", segment + "," + hold, "--dry-run"], 2, "hold")
for technique in ("push", "knead"):
    check(["--cycle-segment", "p," + technique + ",0.1,0.2,0.3,1,0", "--dry-run"], 2, "only accepted for press")
check(["--cycle-segment", segment, "--update-cycle-segment", "next,press,0.1,0.2,0.3,1,5", "--dry-run"], 0, "offline dry-run")
session = subprocess.run([client, "--session", "--environment", "simulation"],
    input="--cycle-segment " + segment + ",5 --dry-run\n--cycle-segment " + segment + " --dry-run\nquit\n",
    env=os.environ.copy(), capture_output=True, text=True, timeout=10)
assert session.returncode == 0 and "hold=5.000s" in session.stdout and "hold=0.000s" in session.stdout, session

contact = ["--contact", "--force-profile", "fixture", "--force-profile-revision", "1"]
for hold in ("0", "2", "5"):
    check(contact + ["--press-force-segment", "p,0.1,0.2,0.3,1,1," + hold,
                     "--dry-run"], 0, "technique=force_press")
for hold in ("-1", "5.01", "nan", "inf"):
    check(contact + ["--press-force-segment", "p,0.1,0.2,0.3,1,1," + hold,
                     "--dry-run"], 2, "hold")
check(contact + ["--press-force-segment", "p,0.1,0.2,0.3,0,1,2", "--dry-run"], 2, "target_normal_force")
check(contact + ["--press-force-segment", "p,0.1,0.2,0.3,1,21,2", "--dry-run"], 2, "1..20")
check(contact + ["--press-force-segment", "p,0.1,0.2,0.3,1,1,2", "--cycle-segment", segment,
                 "--dry-run"], 2, "no geometric")
check(["--contact", "--press-force-segment", "p,0.1,0.2,0.3,1,1,2", "--dry-run"], 2, "profile id/revision")
check(["--environment", "real", "--execute", "--confirm-real-execution", "--task-id", "original",
       "--revision", "2", "--recover-contact", "recovery1", "--force-session", "original/force/1",
       "--dry-run"], 0, "offline dry-run")
check(["--recover-contact", "recovery1", "--force-session", "original/force/1", "--dry-run"], 2, "confirmed real")

# 非法取消时间不得悄悄关闭取消或进入无界时间转换。
for seconds in ("-1", "-0.5", "nan", "inf", "86401"):
    check(["--execute", "--cycle-segment", segment, "--cancel-after", seconds, "--dry-run"],
          2, "cancel-after")
for revision in (" -1", "+1", "1abc", "18446744073709551616"):
    check(["--cycle-segment", segment, "--revision", revision, "--dry-run"], 2, "revision")
check(["--cycle-segment", "p,press,bad,0.2,0.3,1", "--dry-run"], 2, "invalid x='bad'")
check(["--environment", "real", "--execute", "--confirm-real-execution", "--task-id", "",
       "--revision", "1", "--recover-contact", "recovery", "--force-session", "original",
       "--dry-run"], 2, "task_id")
check(["--environment", "real", "--execute", "--confirm-real-execution", "--recover-contact", "recovery",
       "--force-session", "original", "--dry-run"], 2, "explicit original --task-id")

# Humble's generated YAML uses six significant digits. Exact analytic duration
# and integral closure are checked independently by KneadProfileTest.
import yaml
import json
out=check(['--cycle-segment','k,knead,0.1,0.2,0.3,3','--dry-run'],0,'action=continuous_3_circles')
g=yaml.safe_load(out.split('DRY_RUN_GOAL_BEGIN\n')[1].split('DRY_RUN_GOAL_END')[0]);k=g['segments'][0]
assert k['knead_profile_version']==2 and k['knead_cycle_duration']==0 and k['knead_cycles']==3
assert abs(k['knead_action_duration_s']-4.91238898038469)<5e-6
p=json.loads(out.split('DRY_RUN_KNEAD_PROFILES_BEGIN\n')[1].split('DRY_RUN_KNEAD_PROFILES_END')[0])[0]
assert p['cycles']==3 and abs(p['total_distance_m']-.2356194490192345)<1e-12
assert abs(p['total_duration_s']-4.91238898038469)<1e-12
for passage, expected in zip(p['circle_passages'], (1.6707963267948966,3.241592653589793)):
    assert abs(passage['time_s']-expected)<1e-12 and abs(passage['speed_m_s']-.05)<1e-12
assert 'circle_1_pass=1.671s@50.000mm/s circle_2_pass=3.242s@50.000mm/s' in out
out=check(['--cycle-segment','k,knead,0.1,0.2,0.3,3','--knead-peak-speed-mm-s','40','--dry-run'],0,'offline dry-run')
g=yaml.safe_load(out.split('DRY_RUN_GOAL_BEGIN\n')[1].split('DRY_RUN_GOAL_END')[0]);k=g['segments'][0]
assert k['knead_radius']==.0125 and k['knead_peak_speed_m_s']==.04 and k['knead_ramp_duration_s']==.2
assert k['knead_profile_version']==2 and k['knead_cycle_duration']==0
assert abs(k['knead_action_duration_s']-6.090486225480862)<5e-6
for value in ('0','-1','nan','inf'):
    check(['--cycle-segment','k,knead,0,0,0,1','--knead-peak-speed-mm-s',value,'--dry-run'],2,'finite')
check(['--cycle-segment','k,knead,0,0,0,1','--knead-ramp-s','2','--dry-run'],2,'unreachable')
# A valid multi-circle configuration must not be rejected using an imagined one-circle N.
check(['--cycle-segment','k,knead,0,0,0,3','--knead-ramp-s','2','--dry-run'],0,'total_duration=6.712s')
check(['--cycle-segment','k,knead,0,0,0,1','--knead-radius-mm','20','--dry-run'],0,'radius=20.000mm')

check(["--environment", "real", "--execute", "--confirm-real-execution", "--task-id", "original", "--revision", "1", "--recover-contact", "recovery", "--force-session", "original", "--cancel-on-interrupt", "--dry-run"], 2, "not supported for explicit recovery")

# New current-position entry preserves field units and declaration order; no ROS/SDK is opened.
current_options = ["--environment", "real", "--execute", "--confirm-real-execution", "--contact", "--press-mode", "force-round-trip"]
current_output = check(current_options + [
    "--current-segment", "first,knead,0.1,0.2,0.3,2,0,5,10,1",
    "--current-segment", "second,press,0.2,0.3,0.4,3,1.25,4,8,0",
    "--current-segment", "third,push,0.3,0.4,0.5,1,1,6,12,0", "--dry-run"], 0, "offline dry-run")
current_goal = yaml.safe_load(current_output.split("DRY_RUN_GOAL_BEGIN\n")[1].split("DRY_RUN_GOAL_END")[0])
assert current_goal["execution_mode"] == 2
assert [s["segment_id"] for s in current_goal["segments"]] == ["first", "second", "third"]
a, b, c = current_goal["segments"]
assert a["current"] == {"enabled": True, "cycles": 2, "force_n": 0.0, "duration_s": 5.0,
                         "speed_mm_s": 10.0, "radius_mm": 1.0, "press_mode": 0,
                         "frequency_per_min": 0.0, "run_duration_s": 0.0, "stroke_mm": 0.0}
assert b["current"]["force_n"] == 1.25 and c["current"]["speed_mm_s"] == 12
for entry in current_goal["segments"]:
    assert not entry["press_force"]["enabled"]
    assert entry["push_cycles"] == entry["press_cycles"] == entry["knead_cycles"] == 0
    assert entry["repetitions"] == 1
assert "technique=current_knead" in current_output
assert "cycles=3 total_cycles=3" in current_output
current_spec = "p,press,0.1,0.2,0.3,1,0,5,10,0"
check(["--current-segment", current_spec, "--dry-run"], 2, "requires --contact")
check(["--contact", "--current-segment", current_spec, "--dry-run"], 2, "only supports real")
check(current_options + ["--current-segment", current_spec, "--cycle-segment", segment, "--dry-run"], 2, "cannot mix")
check(current_options + ["--current-segment", current_spec, "--force-profile", "unused", "--dry-run"], 2, "unused")
check(current_options + ["--current-segment", "p,press,0,0,0,1,1,5,10,1", "--dry-run"], 2, "radius")
for malformed in ("p,press,0,0,0,0,1,5,10,0", "p,press,0,0,0,257,1,5,10,0",
                  "p,press,0,0,0,1,-1,5,10,0", "p,press,0,0,0,1,1,0,10,0",
                  "p,press,0,0,0,1,1,5,0,0", "p,knead,0,0,0,1,1,5,10,0"):
    check(current_options + ["--current-segment", malformed, "--dry-run"], 2, "current")

draft_output = check(["--environment", "real", "--contact", "--press-mode", "force-round-trip", "--current-segment", current_spec,
                      "--dry-run"], 0, "offline dry-run")
draft_goal = yaml.safe_load(draft_output.split("DRY_RUN_GOAL_BEGIN\n")[1].split("DRY_RUN_GOAL_END")[0])
assert draft_goal["execution_mode"] == 2 and not draft_goal["execute"] and not draft_goal["parameters_confirmed"]

check(current_options + ["--current-segment", current_spec, "--knead-radius-mm", "20", "--dry-run"], 2, "unused")

check(["--environment", "real", "--contact", "--current-segment", current_spec, "--dry-run"], 2, "press-mode")
assert b["current"]["press_mode"] == 1
