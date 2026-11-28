from pathlib import Path
import hashlib,http.client,json,os,shutil,subprocess,sys,threading,time
ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'tools/cabinet_sdk_monitor'
sys.path.insert(0,str(BASE))
import addon_capture as monitor
import analyze
BUILD=Path(os.environ.get('JAKA_MONITOR_BUILD',str(BASE/'build/v2')))
OUT=BUILD/('lifecycle-'+time.strftime('%Y%m%d-%H%M%S'))
OUT.mkdir()
app=OUT/'JakaMassageExecutor';app.mkdir()
tool=OUT/'JakaSdkTimingMonitor';tool.mkdir()
(app/'fake_loop.cpp').write_text('''#include "JAKAZuRobot.h"
#include <signal.h>
#include <unistd.h>
volatile sig_atomic_t keep_running = 1;
void stop(int)
{
  keep_running = 0;
}
int main(int, char **)
{
  signal(SIGTERM, stop);
  JAKAZuRobot robot;
  while (keep_running)
  {
    int n = 0;
    robot.get_tool_id(&n);
    usleep(10000);
  }
  return 0;
}
''')
shutil.copy2(BUILD/'libfake.so',app/'libjakaAPI.so')
cxx=ROOT/'.native/cabinet-gcc12/x-tools/x86_64-centos7-linux-gnu/bin/x86_64-centos7-linux-gnu-g++'
subprocess.check_call([str(cxx),'-std=c++17','-O2','-I'+str(ROOT/'src/jaka_driver/include/jaka_driver'),str(app/'fake_loop.cpp'),'-L'+str(app),'-l:libjakaAPI.so','-Wl,-rpath,$ORIGIN','-o',str(app/'jaka_cabinet_executor')],env=dict(os.environ,TMPDIR=str(BUILD/'tmp')))
for name in ['collector','libjaka_monitor.so']:shutil.copy2(BUILD/name,tool/name)
expected={name:hashlib.sha256((app/name).read_bytes()).hexdigest() for name in ['jaka_cabinet_executor','libjakaAPI.so']}
env=dict(os.environ);env.pop('LD_PRELOAD',None);env.pop('JAKA_MONITOR_SHM',None)
original=subprocess.Popen([str(app/'jaka_cabinet_executor'),'fixture','127.0.0.1','39001','fixture'],cwd=str(app),env=env)
result={'real_vendor_sdk_used':False}
try:
    time.sleep(.08)
    session=monitor.Session(str(tool),str(app),expected,capacity=1000)
    assert session.public['phase']=='ready'
    try:session.start();raise AssertionError('must refuse duplicate')
    except RuntimeError as error:assert 'still exists' in str(error)
    assert session.worker is None and session.collector is None
    result['existing_executor_start_rejected']='pass'
    original.terminate();assert original.wait(timeout=5)==0
    session.start();time.sleep(.15)
    assert session.worker.poll() is None
    try:session.start();raise AssertionError('must refuse repeated capture')
    except RuntimeError:pass
    status=session.finish('offline lifecycle test')
    assert status['phase']=='closed' and status['worker_returncode']==0 and status['collector_returncode']==0
    report=analyze.analyze(str(Path(session.run_dir)/'calls.bin'),str(OUT/'report'))
    assert report['complete'] and report['api_duration']['get_tool_id']['N']>0
    assert report['api_duration']['servo_p']['entered_denominator']==0
    result['lifecycle_parameter_environment_mapping_signal_and_collection']='pass'
    result['observed_fake_getter_calls']=report['api_duration']['get_tool_id']['N']
    server=monitor.HTTPServer(('127.0.0.1',0),monitor.Handler)
    server.token='test-token';server.session=session
    thread=threading.Thread(target=server.serve_forever);thread.start()
    try:
        c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
        c.request('GET','/status');reply=c.getresponse();reply.read();assert reply.status==403;c.close()
        c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
        c.request('POST','/control',json.dumps({'action':'arbitrary-command'}),{'X-Jaka-Monitor-Token':'test-token'})
        reply=c.getresponse();reply.read();assert reply.status==409;c.close()
        c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
        c.request('GET','/calls.bin',headers={'X-Jaka-Monitor-Token':'test-token'})
        reply=c.getresponse();data=reply.read();assert reply.status==200 and data==(Path(session.run_dir)/'calls.bin').read_bytes();c.close()
        result['authenticated_fixed_route_download_and_unknown_action_rejection']='pass'
    finally:server.shutdown();server.server_close();thread.join()
finally:
    if original.poll() is None:original.terminate();original.wait(timeout=5)
    if 'session' in locals() and (session.worker or session.collector):session.finish('test finalizer')
(OUT/'results.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
