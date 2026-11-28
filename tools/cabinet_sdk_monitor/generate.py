#!/usr/bin/env python3
"""Generate ABI-exact wrappers from the frozen 222 interface list (no SDK edits)."""
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[2]
out = Path(__file__).resolve().parent
spec = [
('get_robot_status','RobotStatus *value','value','RobotStatus','r.i[0] = value->errcode; r.i[1] = value->powered_on; r.i[2] = value->enabled; r.i[3] = value->protective_stop; r.i[4] = value->emergency_stop; r.i[5] = value->on_soft_limit; r.i[6] = value->drag_status;'),
('get_motion_status','MotionStatus *value','value','MotionStatus','r.i[0] = value->isOnLimit; r.i[1] = value->isInEstop; r.i[2] = value->isInCollision; r.i[3] = value->paused; r.i[4] = value->inpos; r.i[5] = value->queue; r.i[6] = value->active_queue; copy_motion_bytes(r, value);'),
('get_program_state','ProgramState *value','value','ProgramState','r.i[0] = *value;'),
('get_tcp_position','CartesianPose *value','value','CartesianPose','copy_pose(r, value);'),
('get_joint_position','JointValue *value','value','JointValue','memcpy(r.d, value->jVal, sizeof(r.d));'),
('get_tool_id','int *value','value','int','r.i[0] = *value;'),
('get_tool_data','int id, CartesianPose *value','id, value','CartesianPose','copy_pose(r, value);'),
('get_user_frame_id','int *value','value','int','r.i[0] = *value;'),
('get_ft_ctrl_mode','BOOL *value','value','BOOL','r.i[0] = *value;'),
('is_in_servomove','BOOL *value','value','BOOL','r.i[0] = *value;'),
('get_ft_ctrl_frame','FTFrameType *value','value','FTFrameType','r.i[0] = *value;'),
('get_torque_ref_point','int *value','value','int','r.i[0] = *value;'),
('get_torque_sensor_data','int type, TorqSensorData *value','type, value','TorqSensorData','r.i[0] = value->status; r.i[1] = value->errorCode; memcpy(r.d, &value->data, sizeof(r.d));'),
('servo_p','const CartesianPose *value, MoveMode mode, unsigned int step_num','value, mode, step_num','CartesianPose','')]
symbols = subprocess.check_output(['nm','-D','--defined-only',str(root/'src/jaka_driver/lib/libjakaAPI.so')],text=True).splitlines()
wrappers = []; fake = []; calls = []; names=[]
for idx,(name,args,forward,typ,extract) in enumerate(spec):
    symbol = next(line.split()[-1] for line in symbols if ('%d%sE'%(len(name),name)) in line)
    names.append('"%s"'%symbol)
    types = args.replace('value','').replace(' id','').replace(' type','').replace(' mode','').replace(' step_num','')
    before = 'r.i[8] = id;' if name=='get_tool_data' else 'r.i[8] = type;' if name=='get_torque_sensor_data' else ''
    if idx==13: before = 'if (value) copy_pose(r, value); r.i[8] = mode; r.i[9] = step_num;'
    wrappers.append('''errno_t JAKAZuRobot::%s(%s)
{
  using Function = errno_t (*)(JAKAZuRobot *, %s);
  const auto original = reinterpret_cast<Function>(functions[%d]);
  if (!original) fail_closed();
  if (inside) return original(this, %s);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = %d;
  r.object = reinterpret_cast<uint64_t>(this);
  %s
  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, %s);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      %s
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}
'''%(name,args,types,idx,forward,idx,before,forward,extract))
    extra = ('value->errcode = -17; value->powered_on = 1; value->enabled = 0; value->on_soft_limit = 2;' if idx == 0 else '')
    if idx == 1:
        extra = 'fill_motion(value);'
    check = ('if (id != 17) abort();' if idx == 6 else 'if (type != 3) abort();' if idx == 12 else '')
    if idx == 0:
        check += ' if (getenv("FAKE_RECURSE")) { int nested{}; get_tool_id(&nested); }'
    condition = 'value && !(result != 0 && getenv("FAKE_MOTION_NO_WRITE"))' if idx == 1 else 'value'
    fake.append('''errno_t JAKAZuRobot::%s(%s)
{
  %s
  const int result = behavior(%d);
  if (%s)
  {
    %s
    %s
  }
  errno = EAGAIN;
  return result;
}
'''%(name,args,check,idx,condition,('seen_pose = *value; seen_mode = mode; seen_step = step_num;' if idx==13 else '*value = {};'),extra))
    decl = '%s value{};'%typ
    fw = forward.replace('value','&value').replace('id,','17,').replace('type,','3,').replace('mode,','MoveMode::ABS,').replace('step_num','1')
    calls.append('{ %s int ret = robot->%s(%s); if (ret != expected) abort(); }'%(decl,name,fw))
import re
def format_lines(source):
    source = re.sub(r'^( *)(if \(.*\)) (return .*;|fail_closed\(\);|abort\(\);)$', r'\1\2\n\1  \3', source, flags=re.M)
    source = re.sub(r'^( +)(r\.[^\n]+)$', lambda m: m.group(1) + ('\n' + m.group(1)).join(x.strip() + (';' if not x.strip().endswith(';') else '') for x in m.group(2).split('; ') if x.strip()), source, flags=re.M)
    return '\n'.join(line.rstrip() for line in source.splitlines()) + '\n'
(out/'wrappers.inc').write_text(format_lines('\n'.join(wrappers)))
(out/'symbols.inc').write_text(',\n'.join(names) + '\n')
(out/'fake.inc').write_text('\n'.join(fake))
(out/'calls.inc').write_text('\n'.join(calls) + '\n')
(out/'apis.json').write_text(__import__('json').dumps([x[0] for x in spec]) + '\n')
