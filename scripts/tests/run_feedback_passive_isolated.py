#!/usr/bin/env python3
"""Actual G1 entry with isolated DDS fixtures; fault injection stays in this file."""
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import threading
import time
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from demo_run_record import process_inventory
from feedback_streams import TOPICS


def injected_client(mode,plan_path,output):
    # The same production guard runs before any ROS import/initialization.
    import feedback_passive_client as client
    plan=json.loads(Path(plan_path).read_text());plan['_sha256']=client.sha(plan_path)
    client.validate_plan(plan)
    original=client.FeedbackTopicObserver
    fault_threads=[]
    def observer(*args,**kwargs):
        obj=original(*args,**kwargs)
        if mode=='executor_fault':
            def fault():
                time.sleep(.25);obj._spin_error='synthetic executor exception'
            t=threading.Thread(target=fault);t.start();fault_threads.append(t)
        if mode=='logging_fault':
            args[1].failed.set()
        if mode=='drain_timeout':
            old=obj.streams.sink.write_evidence
            def slow(event,fields):
                if event=='G1_window_end':time.sleep(.3)
                old(event,fields)
            obj.streams.sink.write_evidence=slow
        return obj
    with patch.object(client,'FeedbackTopicObserver',observer):
        result=client.run(plan,None,Path(output))
    for t in fault_threads:t.join(1)
    # A deliberately non-cancellable test IO is allowed to return for cleanup;
    # outcome must remain incomplete after its deadline was exceeded.
    time.sleep(.35 if mode=='drain_timeout' else 0)
    return result


def main(output, modes=None):
    out=Path(output);out.mkdir(exist_ok=False)
    before=process_inventory();thread_ids={t.ident for t in threading.enumerate()}
    (out/'processes-before.json').write_text(json.dumps(before,indent=2))
    isolation=runpy.run_path(str(ROOT/'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    results=[]
    for mode in (modes or ('late_all','no_graph','silent','partial','bad_data','foreign','wrong_type',
                 'executor_fault','logging_fault','drain_timeout')):
        domain=isolation['prepare_test_domain']();os.environ['JAKA_TEST_DOMAIN_ID']=str(domain)
        assert domain not in (0,66) and os.environ['ROS_LOCALHOST_ONLY']=='1'
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from massage_msgs.msg import RobotMsg
        from massage_msgs.srv import NativeForceControl
        import massage_msgs.msg._robot_msg as generated
        from geometry_msgs.msg import TwistStamped,WrenchStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        rclpy.init(args=[])
        executor=MultiThreadedExecutor(num_threads=2)
        stop=threading.Event();nodes=[];requests=[];spin_errors=[]
        kinds=(RobotMsg,TwistStamped,JointState,WrenchStamped,WrenchStamped,String)
        workspace=out/mode;workspace.mkdir()
        def observed_tick():
            # Fixture-only barrier: create endpoints just after an observation
            # tick, giving DDS a full poll interval to associate their identity.
            # The production observer still rejects any unresolved source.
            for f in (workspace/'.agents').glob('*/events.jsonl'):
                try:
                    rows=[json.loads(line) for line in f.read_text().splitlines()]
                except (ValueError,OSError):continue
                starts=[r['at_ns'] for r in rows if r['event']=='G1_window_start']
                ticks=[r['snapshot']['at_monotonic_ns'] for r in rows if r['event']=='G1_graph_snapshot']
                if starts and ticks:return (ticks[-1]-starts[0])/1e9
            return None
        def spin():
            born=time.monotonic();created=False;pubs=[];seq=0;last=0
            try:
                while not stop.is_set():
                    elapsed=time.monotonic()-born
                    tick=observed_tick() if not created and mode!='no_graph' else None
                    if not created and tick is not None and tick>=(2.25 if mode=='late_all' else 0):
                        node=rclpy.create_node('passive_feedback_fixture',enable_rosout=False)
                        nodes.append(node);executor.add_node(node)
                        indices=(0,3) if mode=='partial' else range(6)
                        for i in indices:
                            kind=String if mode=='wrong_type' and i==0 else kinds[i]
                            pubs.append((i,node.create_publisher(kind,TOPICS[i],10),kind))
                        if mode not in ('partial',):
                            def called(request,response):requests.append(request.command);return response
                            node.create_service(NativeForceControl,'/jaka_driver/native_force_control',called)
                        if mode=='foreign':
                            rogue=rclpy.create_node('foreign_fixture',enable_rosout=False);nodes.append(rogue);executor.add_node(rogue)
                        created=True
                    if created and mode!='silent' and elapsed-last>.025:
                        last=elapsed;seq+=1
                        for i,pub,kind in pubs:
                            msg=kind()
                            if hasattr(msg,'header'):
                                msg.header.stamp=nodes[0].get_clock().now().to_msg();msg.header.frame_id='synthetic'
                                if mode=='bad_data' and i==1:msg.header.stamp.sec-=1
                            if isinstance(msg,RobotMsg):msg.motion_state=0;msg.power_state=msg.servo_state=1
                            if isinstance(msg,WrenchStamped):
                                msg.wrench.force.x=float('nan') if mode=='bad_data' and seq<15 else 31.
                                msg.wrench.torque.y=.04
                            if isinstance(msg,String):msg.data=json.dumps(dict(valid=True,controller_code=983151 if mode=='bad_data' and seq<15 else 0,
                                sdk_read_error=0,read_monotonic_ns=time.monotonic_ns(),session_epoch=1,sequence=seq))
                            pub.publish(msg)
                    executor.spin_once(timeout_sec=.01);stop.wait(.0005)
            except Exception as error:spin_errors.append(repr(error))
        thread=threading.Thread(target=spin,name='passive-fixture-spin');thread.start()
        plan=dict(schema='lkc_passive_graph_v1',mode='isolated_fixture',domain=domain,
            expected_node='passive_feedback_fixture',observation_s=10 if mode=='silent' else 4.2 if mode=='late_all' else 1,
            graph_interval_s=1 if mode=='silent' else .25,initialization_s=5,
            close_s=.03 if mode=='drain_timeout' else 2,total_s=20 if mode=='silent' else 15,
            message_prefix=str(Path(generated.__file__).resolve().parents[3]),synthetic=True)
        path=out/(mode+'-plan.json');path.write_text(json.dumps(plan,indent=2))
        command=[sys.executable,str(ROOT/'scripts/feedback_passive_client.py'),'--plan',str(path),'--workspace',str(workspace)]
        if mode in ('executor_fault','logging_fault','drain_timeout'):
            command=[sys.executable,str(Path(__file__).resolve()),'--client-case',mode,str(path),str(workspace)]
        try:
            if mode=='cancel':
                process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
                def cancel():
                    while not stop.wait(.01):
                        if observed_tick() is not None:
                            process.send_signal(signal.SIGINT);return
                canceller=threading.Thread(target=cancel,name='passive-fixture-cancel');canceller.start()
                stdout,stderr=process.communicate(timeout=30);canceller.join(2)
                proc=subprocess.CompletedProcess(command,process.returncode,stdout,stderr)
            else:proc=subprocess.run(command,capture_output=True,text=True,timeout=30)
            (out/(mode+'.stdout')).write_text(proc.stdout);(out/(mode+'.stderr')).write_text(proc.stderr)
            parsed=next(x for x in reversed([json.loads(line) for line in proc.stdout.strip().splitlines()]) if 'outcome' in x)
            o=parsed['outcome']
            assert o['application_service_requests']==o['STATE_requests']==o['SDK_calls_or_connections']==0,o
            assert not requests,requests
            record=Path(parsed['record_path']);events=[json.loads(x) for x in (record/'events.jsonl').read_text().splitlines()]
            assert any(x['event']=='G1_start' for x in events)
            should_complete=mode in ('late_all','no_graph','silent','partial','bad_data')
            unresolved=bool(o.get('final_checks') and
                o['final_checks']['fatal_codes']==['UNRESOLVED_PUBLISHER_IDENTITY'])
            # A real transient unresolved endpoint must still be rejected; it
            # does not invalidate the observed bad content/zero-request test.
            assert o['accepted_passive_evidence']==should_complete or (mode=='bad_data' and unresolved),(mode,o)
            if mode=='late_all':
                delta=(o['first']['expected_node_ns']-o['observation_start_ns'])/1e9
                assert delta>2,(delta,o)
                assert all(s['received']>0 for s in o['shutdown']['streams'].values())
            if mode in ('no_graph','silent'):
                assert all(s['received']==0 and s['first_ns'] is None for s in o['shutdown']['streams'].values())
                assert all(a['first_fresh_assessment_ns'] is None for a in o['assessments'].values())
                assert not o['feedback_connected']
                assert 'G1_CALLBACK_GAPS_OBSERVED' in (record/'faults.jsonl').read_text()
            if mode=='partial':
                assert o['shutdown']['streams'][TOPICS[0]]['received']>0
                assert o['shutdown']['streams'][TOPICS[1]]['received']==0
            if mode=='bad_data':
                assert o['assessments'][TOPICS[3]]['issues']['nonfinite_observation']>0
                assert not o['assessments'][TOPICS[1]]['latest']['fresh']
                assert '$lkc_nonfinite_float64' in (record/'events.jsonl').read_text()
                assert o['assessments'][TOPICS[5]]['issues']['controller_diagnostic_fault']>0
            if mode in ('foreign','wrong_type'):
                assert o['final_checks']['fatal_codes']
            if mode not in ('drain_timeout',):assert o['client_shutdown']
            if mode=='drain_timeout':
                assert not o['recording_complete'];assert not o['shutdown']['worker_joined']
            if mode=='cancel':
                assert o['error']=='USER_INTERRUPTED' and o['client_shutdown']
                assert json.loads(proc.stdout.strip().splitlines()[-1])['child_exit_confirmed']
            results.append(dict(mode=mode,domain=domain,exit_code=proc.returncode,record_path=str(record),
                service_requests_received=len(requests),outcome=o))
        finally:
            stop.set();executor.shutdown(timeout_sec=2);thread.join(2)
            executor._executor.shutdown(wait=False,cancel_futures=True)
            for t in tuple(executor._executor._threads):t.join(2)
            for node in nodes:node.destroy_node()
            rclpy.try_shutdown()
            assert not thread.is_alive() and all(not t.is_alive() for t in executor._executor._threads)
        assert not spin_errors,spin_errors
    after=process_inventory();old={(p['pid'],p.get('start_ticks')) for p in before}
    added=[p for p in after if (p['pid'],p.get('start_ticks')) not in old]
    threads=[t.name for t in threading.enumerate() if t.ident not in thread_ids]
    result=dict(passed=not added and not threads,synthetic=True,results=results,new_processes=added,new_threads=threads,
        processes_after=after,hardware_calls=0,application_requests=0)
    (out/'RESULTS.json').write_text(json.dumps(result,indent=2))
    assert result['passed'],result
    print(json.dumps(dict(passed=True,scenarios=[x['mode'] for x in results],hardware_calls=0)))


if __name__=='__main__':
    if sys.argv[1]=='--client-case':raise SystemExit(injected_client(*sys.argv[2:]))
    main(sys.argv[1],tuple(sys.argv[2:]) or None)
