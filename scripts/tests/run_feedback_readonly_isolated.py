#!/usr/bin/env python3
"""Actual STATE-only client -> local Python fixture, no SDK linkage or device."""
import json
import os
from pathlib import Path
import runpy
import socket
import subprocess
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from demo_run_record import process_inventory
from feedback_readonly_client import SIGNALS
from feedback_streams import TOPICS


def main(output, modes=('normal','late_reply','no_feedback')):
    out=Path(output);out.mkdir(exist_ok=False)
    before=process_inventory();threads_before={t.ident for t in threading.enumerate()}
    (out/'processes-before.json').write_text(json.dumps(before,indent=2))
    isolation=runpy.run_path(str(ROOT/'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    results=[]
    for mode in modes:
        domain=isolation['prepare_test_domain']()  # Own program preflight before ROS init.
        os.environ['JAKA_TEST_DOMAIN_ID']=str(domain)
        assert domain not in (0,66) and os.environ['ROS_LOCALHOST_ONLY']=='1'
        import rclpy
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rosidl_runtime_py.convert import message_to_ordereddict
        from massage_msgs.msg import RobotMsg
        from massage_msgs.srv import NativeForceControl
        import massage_msgs.srv._native_force_control as generated
        from geometry_msgs.msg import TwistStamped,WrenchStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        rclpy.init(args=[])
        node=rclpy.create_node('readonly_feedback_fixture')
        kinds=(RobotMsg,TwistStamped,JointState,WrenchStamped,WrenchStamped,String)
        pubs=[node.create_publisher(k,t,100) for k,t in zip(kinds,TOPICS)]
        seq=0;requests=[]

        def publish():
            nonlocal seq
            seq+=1
            for pub,kind in zip(pubs,kinds):
                m=kind()
                if hasattr(m,'header'):
                    m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='synthetic'
                if isinstance(m,RobotMsg):m.motion_state=0;m.power_state=m.servo_state=1;m.collision_state=0
                if isinstance(m,WrenchStamped):m.wrench.force.x=31.;m.wrench.force.z=2.;m.wrench.torque.y=.04
                if isinstance(m,String):m.data=json.dumps(dict(valid=True,sdk_read_error=0,controller_code=0,
                    read_monotonic_ns=time.monotonic_ns(),sequence=seq,session_epoch=1,
                    motion_state=0,power_state=1,servo_state=1,collision_state=0))
                pub.publish(m)

        def state(request,response):
            requests.append(message_to_ordereddict(request))
            assert request.command==3 and request.session_id==''
            default=NativeForceControl.Request();default.command=3
            assert requests[-1]==message_to_ordereddict(default)
            if mode=='late_reply':time.sleep(.35)
            response.success=True;response.mode_valid=True;response.force_disabled=True
            b=response.read_batch;b.host_id=socket.gethostname()
            b.boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            b.reader_instance_id=f'{b.boot_id}/{os.getpid()}/synthetic';b.feedback_source='state_sdk'
            b.batch_id=len(requests);b.valid=b.mode_valid=b.joints_valid=True
            b.start_monotonic_ns=time.monotonic_ns();b.signal_names=SIGNALS
            b.signal_start_monotonic_ns=[b.start_monotonic_ns+i for i in range(9)]
            b.signal_end_monotonic_ns=[b.start_monotonic_ns+i+1 for i in range(9)]
            b.signal_error_codes=[0]*9;b.compensated_wrench_raw=[31.,2.,3.,.01,.02,.04]
            b.end_monotonic_ns=time.monotonic_ns()
            response.response_send_monotonic_ns=time.monotonic_ns()
            return response

        group=ReentrantCallbackGroup()
        service=(None if mode=='no_service' else node.create_service(
            NativeForceControl,'/jaka_driver/native_force_control',state,callback_group=group))
        timer=node.create_timer(.02,publish)
        if mode=='no_feedback':timer.cancel()
        executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
        stop=threading.Event();spin_errors=[]
        def spin():
            try:
                while not stop.is_set():
                    executor.spin_once(timeout_sec=.02);stop.wait(.0005)
            except Exception as error:spin_errors.append(str(error))
        thread=threading.Thread(target=spin,name='readonly-fixture-spin');thread.start()
        plan=dict(schema='lkc_readonly_run_v1',mode='isolated_fixture',domain=domain,
            expected_node='readonly_feedback_fixture',service='/jaka_driver/native_force_control',
            request=dict(command=3,session_id=''),maximum_requests=3,
            request_slots_relative_s=[.2,.6,.9],observation_s=1.2,future_wait_s=.1 if mode=='late_reply' else .3,
            service_discovery_s=.4 if mode=='no_feedback' else .7 if mode=='no_service' else 2,
            observer_deadline_s=6,message_prefix=str(Path(generated.__file__).resolve().parents[3]),
            synthetic=True)
        path=out/(mode+'-plan.json');path.write_text(json.dumps(plan,indent=2))
        try:
            result=subprocess.run([sys.executable,str(ROOT/'scripts/feedback_readonly_client.py'),
                '--plan',str(path),'--workspace',str(out)],capture_output=True,text=True,timeout=12)
            (out/(mode+'.stdout')).write_text(result.stdout);(out/(mode+'.stderr')).write_text(result.stderr)
            parsed=json.loads(result.stdout.strip().splitlines()[-1]);o=parsed['outcome']
            assert o['client_shutdown'] and not o['logging_failed'],o
            assert o['requests_attempted']==dict(normal=3,late_reply=1,no_feedback=0,no_service=0)[mode],o
            assert len(requests)==o['requests_attempted'],requests
            assert o['accepted_readonly_evidence']==(mode=='normal'),o
            if mode=='late_reply':
                assert o['requests'][0]['result'].startswith('UNKNOWN')
                assert o['requests'][0]['late_reply_saved']
                assert all(x['result']=='NOT_SENT' for x in o['requests'][1:])
            if mode=='no_feedback':
                assert all(x['result']=='NOT_SENT' for x in o['requests'])
                assert 'nodes_at_deadline' in o['preflight']
                assert o['preflight']['rmw_identifier']
                assert (Path(parsed['record_path'])/'faults.jsonl').read_text()
            if mode=='no_service':
                assert all(x['result']=='NOT_SENT' for x in o['requests'])
                assert all(s['received']>0 for s in o['observer_shutdown']['streams'].values())
                assert o['preflight']['structured_checks']['service_transport']['reason_code']=='STATE_SERVICE_NOT_READY'
                assert o['preflight']['structured_checks']['R1_passive_admission']['status']=='ready'
                assert o['preflight']['deadline_reason']=='STARTUP_DISCOVERY_DEADLINE'
            results.append(dict(mode=mode,domain=domain,client_exit=result.returncode,
                record_path=parsed['record_path'],requests_received=len(requests),outcome=o))
        finally:
            (out/(mode+'-requests.json')).write_text(json.dumps(requests,indent=2))
            stop.set();executor.shutdown(timeout_sec=2);thread.join(2)
            executor._executor.shutdown(wait=False,cancel_futures=True)
            for t in tuple(executor._executor._threads):t.join(2)
            assert not thread.is_alive() and all(not t.is_alive() for t in executor._executor._threads)
            node.destroy_node();rclpy.try_shutdown()
        assert not spin_errors,spin_errors
    after=process_inventory();old={(p['pid'],p.get('start_ticks')) for p in before}
    added=[p for p in after if (p['pid'],p.get('start_ticks')) not in old]
    remaining=[t.name for t in threading.enumerate() if t.ident not in threads_before]
    (out/'RESULTS.json').write_text(json.dumps(dict(passed=True,synthetic=True,results=results,
        processes_after=after,new_processes=added,new_threads=remaining,hardware_calls=0),indent=2))
    assert not added and not remaining,(added,remaining)
    print(json.dumps(dict(passed=True,scenarios=[r['mode'] for r in results],hardware_calls=0)))


if __name__=='__main__':main(sys.argv[1],tuple(sys.argv[2:]) or ('normal','late_reply','no_feedback'))
