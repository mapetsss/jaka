#!/usr/bin/env python3
"""G1: bounded passive subscriptions and local graph reads. No application requests."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from demo_run_record import RunRecord, process_identity, process_inventory, write_all
from feedback_policy import LEGACY_150_POLICY
from feedback_discovery import DiscoveryEvidence, SampleAssessment, local_graph
from feedback_host_evidence import process_evidence, verify_driver
from feedback_streams import TOPICS
from feedback_topic_observer import FeedbackTopicObserver

ROOT=Path(__file__).resolve().parents[1]
LOCAL_CLOSURE=tuple('scripts/'+n for n in ('feedback_passive_client.py','feedback_discovery.py',
    'feedback_host_evidence.py','feedback_topic_observer.py','feedback_streams.py','demo_run_record.py'))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def claim_attempt(path, plan_sha256, identity):
    """Exclusive durable intent. A failed/partial claim is consumed, not retried."""
    path=Path(path)
    fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    try:
        write_all(fd,(json.dumps(dict(plan_sha256=plan_sha256,process=identity,
            claimed_monotonic_ns=time.monotonic_ns(),maximum_attempts=1))+'\n').encode())
        os.fsync(fd)
    finally:os.close(fd)
    directory=os.open(path.parent,os.O_DIRECTORY)
    try:os.fsync(directory)
    finally:os.close(directory)


def validate_plan(plan, authorization=None, *, require_authorization=True):
    if plan['schema']!='lkc_passive_graph_v1' or any(k in plan for k in ('request','service','maximum_requests')):
        raise ValueError('G1 schema has no application request capability')
    for key in ('observation_s','graph_interval_s','initialization_s','close_s','total_s'):
        if type(plan[key]) not in (int,float) or not 0<plan[key]<=30:
            raise ValueError('invalid bounded schedule: '+key)
    if plan['total_s']<plan['initialization_s']+plan['observation_s']+plan['close_s']:
        raise ValueError('total does not cover initialization/window/close')
    if plan['graph_interval_s']>plan['observation_s']:
        raise ValueError('graph interval outside observation')
    if str(plan['domain'])!=os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('domain mismatch before ROS init')
    if plan['mode']=='field':
        if (plan['domain']!=66 or os.environ.get('ROS_LOCALHOST_ONLY')!='0' or
            plan['expected_node']!='jaka_driver' or
            [plan[k] for k in ('observation_s','graph_interval_s','initialization_s','close_s','total_s')]!=[10,1,5,2,20]):
            raise ValueError('field G1 protocol is fixed, no extension/retry')
        required={str(ROOT/r) for r in LOCAL_CLOSURE}
        if not required.issubset(plan.get('source_closure',{})) or not plan.get('message_files'):
            raise ValueError('missing actual entry/dependency/message closure')
        if require_authorization and (not authorization or
            authorization.get('plan_sha256')!=plan['_sha256'] or
            authorization.get('scope')!='G1_passive_no_requests_10s' or
            authorization.get('explicit_user_authorization') is not True or not authorization.get('source')):
            raise RuntimeError('no matching current G1 authorization')
    elif plan['mode']=='isolated_fixture':
        if (plan['domain'] in (0,66) or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or
            os.environ.get('JAKA_TEST_DOMAIN_ID')!=str(plan['domain']) or
            plan['expected_node']!='passive_feedback_fixture'):
            raise RuntimeError('refuse real/unknown fixture domain')
    else:raise ValueError('unknown G1 mode')


def guards(plan):
    for group in ('source_closure','message_files'):
        for path,expected in plan.get(group,{}).items():
            if sha(path)!=expected:raise RuntimeError('changed '+group+': '+path)
    if plan['mode']=='field':
        if any(os.environ.get(k)!=v for k,v in plan['launch_environment'].items()):
            raise RuntimeError('observer launch environment differs from frozen plan')
        if sha('/proc/self/exe')!=plan['python_executable_sha256']:
            raise RuntimeError('Python executable differs from frozen plan')
        current=verify_driver(plan['driver_evidence'])
        expected=current['identity']
        allowed={(expected['pid'],expected['start_ticks'])}
        parent=process_identity(os.getppid())
        if os.environ.get('LKC_G1_SUPERVISOR_PID')==str(os.getppid()) and parent:
            args=Path(f'/proc/{os.getppid()}/cmdline').read_bytes().split(b'\0')
            if str(Path(__file__).resolve()).encode() in args:
                allowed.add((parent['pid'],parent['start_ticks']))
        others=[r for r in process_inventory() if r.get('domain')=='66' and
            (r['pid'],r.get('start_ticks')) not in allowed]
        if others:raise RuntimeError('unexpected real-domain process identity')
        return current
    return None


def run(plan, authorization, workspace):
    entered=time.monotonic_ns()
    outer=entered+int(plan['total_s']*1e9)
    init_end=entered+int(plan['initialization_s']*1e9)
    record=RunRecord(workspace)
    print(json.dumps(dict(record_started=str(record.path))),flush=True)
    outcome=dict(result='incomplete',recording_complete=False,feedback_connected=False,
        application_service_requests=0,STATE_requests=0,SDK_calls_or_connections=0,control_messages_published=0,
        physical_no_contact_confirmed=False,strict_contact_verified=False,hardware_samples=None,hardware_drops=None,
        entered_ns=entered,outer_deadline_ns=outer,initialization_deadline_ns=init_end,
        observation_start_ns=None,observation_end_ns=None,observed_duration_s=None,first=None)
    node=observer=None
    initialized=False
    final_snapshot=None
    evidence=DiscoveryEvidence(plan['expected_node'],'feedback_passive_client', policy=LEGACY_150_POLICY)
    samples=None
    def init_guard():
        if record.failed.is_set():raise RuntimeError('RECORDING_FAILED')
        if time.monotonic_ns()>=init_end:raise RuntimeError('INITIALIZATION_DEADLINE')
    try:
        record.save('plan.json',plan)
        if authorization:record.save('authorization.json',authorization)
        record.event('G1_start',entered_ns=entered,initialization_deadline_ns=init_end,outer_deadline_ns=outer)
        validate_plan(plan,authorization)
        if plan['mode']=='field':
            claim_path=Path(plan['invocation_claim'])
            if os.environ.get('LKC_G1_CLAIM_PATH')!=str(claim_path):
                raise RuntimeError('field worker requires its one-shot supervisor claim')
            claim=json.loads(claim_path.read_text())
            parent=process_identity(os.getppid())
            if (not parent or claim['plan_sha256']!=plan['_sha256'] or
                (parent['pid'],parent['start_ticks'])!=(claim['process']['pid'],claim['process']['start_ticks'])):
                raise RuntimeError('one-shot supervisor identity changed')
            claim_attempt(claim_path.with_name('G1-worker.claim.json'),plan['_sha256'],process_identity(os.getpid()))
        driver=guards(plan)
        if driver:record.save('driver-host-before.json',driver)
        init_guard()
        import rclpy
        import massage_msgs.msg._robot_msg as generated
        if not Path(generated.__file__).resolve().is_relative_to(Path(plan['message_prefix']).resolve()):
            raise RuntimeError('wrong message import prefix')
        record.event('ROS_initialization_begin',at_ns=time.monotonic_ns())
        rclpy.init(args=[]);initialized=True
        outcome['ROS_initialized_ns']=time.monotonic_ns()
        init_guard()
        node=rclpy.create_node('feedback_passive_client',enable_rosout=False,start_parameter_services=False)
        outcome['node_created_ns']=time.monotonic_ns()
        samples=SampleAssessment(lambda:node.get_clock().now().nanoseconds, policy=LEGACY_150_POLICY)
        observer=FeedbackTopicObserver(node,record,capacity=1,inspect=samples.inspect,capture_qos_events=True,
            source_identity=dict(domain=plan['domain'],expected_node=plan['expected_node'],mode='passive_no_requests'))
        if not observer.started.wait(max(0,(init_end-time.monotonic_ns())/1e9)):
            raise RuntimeError('EXECUTOR_START_DEADLINE')
        outcome.update(subscription_created_ns=observer.subscription_created_ns,
            executor_started_ns=observer.executor_start_ns,initialization_completed_ns=time.monotonic_ns())
        observer.streams.submit_evidence('G1_executor_started',at_ns=observer.executor_start_ns,
            subscription_created_ns=observer.subscription_created_ns)
        init_guard()
        from rclpy.utilities import get_rmw_implementation_identifier
        host=process_evidence(os.getpid())
        if any('libjakaAPI' in k for k in host['mapped_libraries']):raise RuntimeError('SDK unexpectedly mapped')
        record.save('observer-host.json',dict(host=host,actual_RMW_local_API=get_rmw_implementation_identifier(),
            generated_robot_message=str(Path(generated.__file__).resolve()),generated_robot_message_sha256=sha(generated.__file__),
            imported_message_modules={t:dict(path=sys.modules[sub.msg_type.__module__].__file__,
                sha256=sha(sys.modules[sub.msg_type.__module__].__file__)) for t,sub in zip(TOPICS,observer.subscriptions)}))
        # This origin is fixed once: executor spin entry, not first discovery or packet.
        start=observer.executor_start_ns
        end=start+int(plan['observation_s']*1e9)
        if end+int(plan['close_s']*1e9)>outer:raise RuntimeError('INSUFFICIENT_WINDOW_BUDGET')
        outcome.update(observation_start_ns=start,observation_deadline_ns=end,
            subscription_created_ns=observer.subscription_created_ns,executor_started_ns=start)
        observer.streams.submit_evidence('G1_window_start',at_ns=start,deadline_ns=end,
            first_poll_after_ns=time.monotonic_ns()-start)
        tick=0
        while True:
            now=time.monotonic_ns()
            if now>=outer:raise RuntimeError('TOTAL_DEADLINE')
            executor_ok=observer.thread.is_alive() and observer._spin_error is None
            healthy=observer.streams.healthy() and not record.failed.is_set()
            graph=local_graph(node,observer)
            final_snapshot=evidence.evaluate(graph,observer.statistics(),samples.snapshot(),
                now=time.monotonic_ns(),executor_ok=executor_ok,recording_ok=healthy)
            observer.streams.submit_evidence('G1_graph_snapshot',snapshot=final_snapshot)
            if final_snapshot['fatal_codes']:
                observer.streams.submit_evidence('fault',reason_code='G1_FATAL_EVIDENCE',
                    fatal_codes=final_snapshot['fatal_codes'],first_blocking=final_snapshot['first_blocking'])
                raise RuntimeError('G1_FATAL_EVIDENCE')
            if plan['mode']=='field':
                # OS identity only; never reads device state or calls a service.
                identity=process_identity(plan['driver_evidence']['identity']['pid'])
                if not identity or identity['start_ticks']!=plan['driver_evidence']['identity']['start_ticks']:
                    raise RuntimeError('DRIVER_IDENTITY_CHANGED')
            if time.monotonic_ns()>=end:break
            tick+=1
            due=min(end,start+int(tick*plan['graph_interval_s']*1e9))
            while time.monotonic_ns()<due:
                if observer._spin_error or not observer.thread.is_alive():raise RuntimeError('EXECUTOR_FAILED')
                if not observer.streams.healthy() or record.failed.is_set():raise RuntimeError('RECORDING_FAILED')
                time.sleep(min(.02,max(0,(due-time.monotonic_ns())/1e9)))
        outcome['result']='passive_window_observed'
        gaps=[t for t,s in observer.statistics().items() if not s['received']]
        if gaps:
            observer.streams.submit_evidence('fault',reason_code='G1_CALLBACK_GAPS_OBSERVED',
                fatal=False,topics_without_callback=gaps,unmet=final_snapshot['unmet'])
    except (Exception,KeyboardInterrupt) as error:
        outcome.update(result='incomplete_no_retry',error='USER_INTERRUPTED' if isinstance(error,KeyboardInterrupt) else str(error),exception_type=type(error).__name__)
        outcome['failure_snapshot']=final_snapshot
        if observer:observer.streams.submit_evidence('fault',reason_code='G1_ABORT',error=str(error))
        else:record.event('fault',reason_code='G1_INITIALIZATION_ABORT',error=str(error))
    finally:
        # Also capture the final state after an executor/recording exception;
        # the preceding regular poll is not evidence of health at failure.
        if observer is not None and node is not None:
            try:
                final_snapshot=evidence.evaluate(local_graph(node,observer),observer.statistics(),samples.snapshot(),
                    now=time.monotonic_ns(),executor_ok=observer.thread.is_alive() and observer._spin_error is None,
                    recording_ok=observer.streams.healthy() and not record.failed.is_set())
                observer.streams.submit_evidence('G1_final_snapshot',snapshot=final_snapshot)
                if final_snapshot['fatal_codes'] and outcome['result']=='passive_window_observed':
                    outcome.update(result='incomplete_no_retry',error='FINAL_EVIDENCE_INVALID')
            except Exception as error:
                outcome.update(result='incomplete_no_retry',final_snapshot_error=str(error))
        stop=time.monotonic_ns()
        if outcome['observation_start_ns'] is not None:
            outcome.update(observation_end_ns=stop,observed_duration_s=(stop-outcome['observation_start_ns'])/1e9)
        close_deadline=min(outer,stop+int(plan['close_s']*1e9))
        outcome['close_deadline_ns']=close_deadline
        if observer:
            observer.streams.submit_evidence('G1_window_end',at_ns=stop,result=outcome['result'],
                reason_code='OBSERVATION_DEADLINE_REACHED' if outcome['result']=='passive_window_observed' else 'ABORT_BEFORE_WINDOW_DEADLINE')
            shutdown=observer.close(max(0,(close_deadline-time.monotonic_ns())/1e9))
        else:shutdown=dict(complete=True,executor_closed=True,worker_joined=True,streams={},metadata={})
        outcome['shutdown']=shutdown
        if node is not None and shutdown['executor_closed']:node.destroy_node()
        if initialized and shutdown['executor_closed']:
            import rclpy
            rclpy.try_shutdown()
        outcome['first']=evidence.first
        outcome['assessments']=samples.snapshot() if samples else None
        for topic in TOPICS:
            s=shutdown['streams'].get(topic,{})
            a=outcome['assessments'][topic] if outcome['assessments'] else {}
            outcome['first']['topics'][topic].update(t_first_message_ns=s.get('first_ns'),
                t_first_valid_ns=a.get('first_valid_assessment_ns'),
                t_first_fresh_ns=a.get('first_fresh_assessment_ns'),
                valid_fresh_time_kind='first worker assessment, not original sensor time')
        outcome['final_checks']=final_snapshot
        outcome['closed_ns']=time.monotonic_ns()
        outcome['client_shutdown']=shutdown['executor_closed'] and shutdown['worker_joined']
        outcome['recording_complete']=bool(shutdown['complete'] and not record.failed.is_set() and outcome['client_shutdown'])
        outcome['feedback_connected']=bool(shutdown['streams'] and all(s['received']>0 for s in shutdown['streams'].values()))
        outcome['window_completed']=outcome['result']=='passive_window_observed'
        outcome['accepted_passive_evidence']=outcome['window_completed'] and outcome['recording_complete']
        # Final receipt is written only after the worker exits. Never contend
        # with a hung IO worker; the supervisor preserves an incomplete receipt.
        if shutdown['worker_joined']:
            record.event('G1_closed',result=outcome['result'],client_shutdown=outcome['client_shutdown'])
            outcome['recording_complete'] &= not record.failed.is_set()
            outcome['accepted_passive_evidence'] &= outcome['recording_complete']
            record.save('outcome.json',outcome)
            record.close()
        else:
            outcome.update(recording_complete=False,accepted_passive_evidence=False)
    print(json.dumps(dict(record_path=str(record.path),outcome=outcome),ensure_ascii=False),flush=True)
    return 0 if outcome['accepted_passive_evidence'] else 2


def supervised(args,plan):
    """Hard bound even if middleware init or disk IO does not return.

    Signals target only the process group created for this one observer, never
    the existing driver/daemon. There is one launch and no automatic retry.
    """
    command=[sys.executable,str(Path(__file__).resolve()),'--worker','--plan',str(args.plan),
             '--workspace',str(args.workspace)]
    if args.authorization:command+=['--authorization',str(args.authorization)]
    env=dict(os.environ,LKC_G1_SUPERVISOR_PID=str(os.getpid()))
    if plan['mode']=='field':
        claim_attempt(plan['invocation_claim'],plan['_sha256'],process_identity(os.getpid()))
        env['LKC_G1_CLAIM_PATH']=plan['invocation_claim']
    child=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,
        start_new_session=True,env=env)
    hard_end=time.monotonic()+plan['total_s']+4
    def interrupted(signum,frame):
        raise KeyboardInterrupt()
    previous_term=signal.signal(signal.SIGTERM,interrupted)
    try:
        try:
            stdout,stderr=child.communicate(timeout=plan['total_s']+2)
            print(stdout,end='');print(stderr,end='',file=sys.stderr)
            return child.returncode
        except (subprocess.TimeoutExpired,KeyboardInterrupt) as error:
            cancelled=isinstance(error,KeyboardInterrupt)
            stdout=stderr=''
            signals=([(signal.SIGINT,plan['close_s']+1)] if cancelled else [])+[
                (signal.SIGTERM,1),(signal.SIGKILL,1)]
            for signum,budget in signals:
                try:os.killpg(child.pid,signum)
                except ProcessLookupError:pass
                try:
                    stdout,stderr=child.communicate(timeout=max(.001,min(budget,hard_end-time.monotonic())))
                    break
                except (subprocess.TimeoutExpired,KeyboardInterrupt) as failure:
                    if isinstance(failure,subprocess.TimeoutExpired):
                        stdout=failure.output or '';stderr=failure.stderr or ''
            if isinstance(stdout,bytes):stdout=stdout.decode(errors='replace')
            if isinstance(stderr,bytes):stderr=stderr.decode(errors='replace')
            print(stdout,end='');print(stderr,end='',file=sys.stderr)
            print(json.dumps(dict(result='supervisor_interrupted' if cancelled else 'supervisor_deadline_incomplete',
                recording_complete=False,child_pid=child.pid,child_exit=child.poll(),
                child_exit_confirmed=child.poll() is not None,retries=0,application_service_requests=0)))
            return 2
    finally:
        signal.signal(signal.SIGTERM,previous_term)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,required=True)
    parser.add_argument('--authorization',type=Path)
    parser.add_argument('--workspace',type=Path,required=True)
    parser.add_argument('--check-plan',action='store_true',help='OS-only closure/identity check, no ROS init')
    parser.add_argument('--worker',action='store_true',help=argparse.SUPPRESS)
    args=parser.parse_args()
    plan=json.loads(args.plan.read_text());plan['_sha256']=sha(args.plan)
    authorization=json.loads(args.authorization.read_text()) if args.authorization else None
    # Check schedule before launching a child; no unbounded budget supplied by a plan.
    validate_plan(plan,authorization,require_authorization=not args.check_plan)
    if args.check_plan:
        guards(plan)
        print(json.dumps(dict(plan_valid=True,ROS_initialized=False,requests=0)))
        return 0
    return run(plan,authorization,args.workspace) if args.worker else supervised(args,plan)


if __name__=='__main__':raise SystemExit(main())
