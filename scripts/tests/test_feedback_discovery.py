"""Risk-focused classification/clock/metadata failure tests; never imports ROS."""
import copy
import contextlib
import io
import json
import os
from pathlib import Path
import sys
import threading
import time
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from feedback_discovery import (DiscoveryEvidence,EvidenceBook,SampleAssessment,TYPES,assess_sample,
    bounded_deadline)
from feedback_passive_client import validate_plan,claim_attempt,supervised
from feedback_streams import FeedbackStreams,TOPICS


class ExactSampleAssessmentTests(unittest.TestCase):
    def test_new_snapshot_does_not_reuse_stale_recorder_assessment(self):
        from feedback_streams import freeze
        recorder=SampleAssessment(lambda:2_000_000_000)
        recorder.inspect(TOPICS[2],dict(header=dict(stamp=dict(sec=1,nanosec=799_000_000)),position=[0.]*6))
        self.assertFalse(recorder.snapshot()[TOPICS[2]]['latest']['fresh'])
        snapshot=freeze(dict(header=dict(stamp=dict(sec=1,nanosec=940_000_000)),position=[0.]*6))
        decision=assess_sample(TOPICS[2],snapshot,2_000_000_000,now_ns=123)
        self.assertTrue(decision['valid']);self.assertTrue(decision['fresh'])
        self.assertEqual(60_000_000,decision['source_age_ns'])
        self.assertEqual(123,decision['assessed_ns'])
        self.assertEqual(201_000_000,recorder.snapshot()[TOPICS[2]]['latest']['source_age_ns'])

    def test_exact_source_limit_backward_clock_and_frozen_nonfinite_rejected(self):
        from feedback_streams import freeze
        raw=dict(header=dict(stamp=dict(sec=1,nanosec=0)),position=[0.]*6)
        self.assertTrue(assess_sample(TOPICS[2],freeze(raw),1_200_000_000)['fresh'])
        self.assertFalse(assess_sample(TOPICS[2],freeze(raw),1_200_000_001)['fresh'])
        self.assertFalse(assess_sample(TOPICS[2],freeze(raw),999_999_999)['valid'])
        raw['position'][0]=float('nan')
        self.assertIn('nonfinite_observation',assess_sample(TOPICS[2],freeze(raw),1_000_000_001)['issues'])


def fixture():
    graph=dict(nodes=[dict(name='client',namespace='/')],services=[],owners=[],errors=[],topics={})
    stats={t:dict(received=0,first_ns=None,last_ns=None,event_counts={}) for t in TOPICS}
    assessments=SampleAssessment(lambda:1).snapshot()
    for t in TOPICS:
        graph['topics'][t]=dict(publishers=[],subscription_qos={},matched_count=None,
            matched_source='unavailable')
    return graph,stats,assessments


def publisher(topic):
    return dict(name='driver',namespace='/',type=TYPES[topic],gid='abc',qos_compatibility='OK')


class DiscoveryTests(unittest.TestCase):
    def test_supervisor_timeout_and_interrupt_signal_only_owned_group(self):
        import argparse
        import signal
        import subprocess
        class Child:
            pid=424242
            returncode=-9
            def __init__(self,cancel):self.calls=[];self.failures=[KeyboardInterrupt() if cancel else subprocess.TimeoutExpired('fixture',22)]+[subprocess.TimeoutExpired('fixture',1)]*(2 if cancel else 1)
            def communicate(self,timeout):
                self.calls.append(timeout)
                if self.failures:raise self.failures.pop(0)
                return '',''
            def poll(self):return self.returncode
        args=argparse.Namespace(plan=Path('fixture.json'),workspace=Path('.'),authorization=None)
        for cancelled in (False,True):
            child=Child(cancelled);sent=[]
            with patch('feedback_passive_client.subprocess.Popen',return_value=child),\
                 patch('feedback_passive_client.signal.signal'),\
                 patch('feedback_passive_client.os.killpg',side_effect=lambda pid,sig:sent.append((pid,sig))),\
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(2,supervised(args,dict(mode='isolated_fixture',total_s=20,close_s=2)))
            self.assertEqual([424242]*len(sent),[pid for pid,sig in sent])
            self.assertEqual(([signal.SIGINT] if cancelled else [])+[signal.SIGTERM,signal.SIGKILL],[sig for pid,sig in sent])
            self.assertEqual(22,child.calls[0]);self.assertTrue(all(0<t<=3 for t in child.calls[1:]))

    def test_one_shot_claim_is_not_overwritten_or_retried(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'claim.json'
            claim_attempt(p,'frozen',dict(pid=123,start_ticks='456'))
            original=p.read_bytes()
            with self.assertRaises(FileExistsError):claim_attempt(p,'other',dict(pid=999))
            self.assertEqual(original,p.read_bytes())
            self.assertEqual('frozen',json.loads(original)['plan_sha256'])

    def evaluate(self,g,s,a):
        return DiscoveryEvidence('driver','client').evaluate(g,s,a,now=1000,
            executor_ok=True,recording_ok=True)

    def test_independent_layers_missing_type_qos_matched_and_sources(self):
        g,s,a=fixture();r=self.evaluate(g,s,a)
        self.assertEqual('EXPECTED_NODE_ABSENT',r['checks']['nodes']['reason_code'])
        self.assertEqual('STATE_ENDPOINT_ABSENT',r['checks']['service_graph']['reason_code'])
        self.assertEqual('MATCH_COUNT_UNAVAILABLE',r['checks'][TOPICS[0]+'/matched']['reason_code'])
        g['topics'][TOPICS[0]]['publishers']=[publisher(TOPICS[0])]
        g['topics'][TOPICS[0]]['matched_count']=1
        r=self.evaluate(g,s,a)
        self.assertEqual('MATCHED_NO_CALLBACK',r['checks'][TOPICS[0]+'/callback']['reason_code'])
        self.assertIsNone(r['first']['expected_node_ns'])
        for key,value,code in [('type','std_msgs/msg/String','ILLEGAL_TOPIC_TYPE'),
            ('name','unknown','FOREIGN_OR_DUPLICATE_PUBLISHER')]:
            changed=copy.deepcopy(g);changed['topics'][TOPICS[0]]['publishers'][0][key]=value
            self.assertIn(code,self.evaluate(changed,s,a)['fatal_codes'])
        changed=copy.deepcopy(g);changed['topics'][TOPICS[0]]['publishers'][0]['qos_compatibility']='ERROR'
        self.assertEqual('QOS_INCOMPATIBLE',self.evaluate(changed,s,a)['checks'][TOPICS[0]+'/qos']['reason_code'])
        changed=copy.deepcopy(g);changed['nodes']*=2
        self.assertIn('FOREIGN_OR_DUPLICATE_NODE',self.evaluate(changed,s,a)['fatal_codes'])
        e=DiscoveryEvidence('driver','client')
        e.evaluate(g,s,a,now=1000,executor_ok=True,recording_ok=True)
        g['topics'][TOPICS[0]]['publishers'][0]['gid']='new'
        self.assertIn('PUBLISHER_IDENTITY_CHANGED',e.evaluate(g,s,a,now=2000,
            executor_ok=True,recording_ok=True)['fatal_codes'])

    def test_unknown_wait_confirmation_fixed_deadline_and_latched_binding(self):
        g,s,a=fixture();t=TOPICS[0]
        p=publisher(t);p.update(name='_NODE_NAME_UNKNOWN_',namespace='_NODE_NAMESPACE_UNKNOWN_')
        g['topics'][t]['publishers']=[p]
        e=DiscoveryEvidence('driver','client',discovery_s=1)
        def run(now):return e.evaluate(g,s,a,now=now,executor_ok=True,recording_ok=True)
        first=run(1000)
        self.assertFalse(first['fatal_codes'])
        self.assertEqual('PUBLISHER_IDENTITY_PENDING',first['checks'][t+'/publisher']['reason_code'])
        self.assertEqual(first['discovery_deadline_ns'],run(100000)['discovery_deadline_ns'])
        p.update(name='driver',namespace='/')
        self.assertEqual('ready',run(100001)['checks'][t+'/publisher']['status'])
        p['gid']='restart'
        self.assertIn('PUBLISHER_IDENTITY_CHANGED',run(100002)['fatal_codes'])
        p['gid']='abc'
        self.assertIn('PUBLISHER_IDENTITY_CHANGED',run(100003)['fatal_codes'])
        p.update(name='_NODE_NAME_UNKNOWN_',namespace='_NODE_NAMESPACE_UNKNOWN_')
        late=DiscoveryEvidence('driver','client',discovery_s=1)
        late.evaluate(g,s,a,now=1000,executor_ok=True,recording_ok=True)
        self.assertIn('UNRESOLVED_PUBLISHER_DEADLINE',late.evaluate(g,s,a,now=1000001000,
            executor_ok=True,recording_ok=True)['fatal_codes'])

    def test_production_registry_allows_unrelated_legal_nodes_but_not_key_conflict(self):
        g,s,a=fixture();g['nodes'] += [dict(name='move_group',namespace='/')]
        e=DiscoveryEvidence('driver','client',strict_passive_nodes=False)
        self.assertFalse(e.evaluate(g,s,a,now=1,executor_ok=True,recording_ok=True)['fatal_codes'])
        p=publisher(TOPICS[0]);g['topics'][TOPICS[0]]['publishers']=[p,dict(p)]
        self.assertIn('FOREIGN_OR_DUPLICATE_PUBLISHER',e.evaluate(g,s,a,now=2,
            executor_ok=True,recording_ok=True)['fatal_codes'])
        e=DiscoveryEvidence('driver','client',strict_passive_nodes=False)
        p['type']='std_msgs/msg/String';g['topics'][TOPICS[0]]['publishers']=[p]
        self.assertIn('ILLEGAL_TOPIC_TYPE',e.evaluate(g,s,a,now=3,
            executor_ok=True,recording_ok=True)['fatal_codes'])
        p['type']=TYPES[TOPICS[0]]
        self.assertIn('ILLEGAL_TOPIC_TYPE',e.evaluate(g,s,a,now=4,
            executor_ok=True,recording_ok=True)['fatal_codes'])

    def test_transitions_faults_and_actual_freshness_are_distinct(self):
        b=EvidenceBook()
        for now,state,code in [(1,'waiting','ABSENT'),(2,'waiting','ABSENT'),(3,'ready','FOUND'),(4,'waiting','ABSENT')]:
            b.put('node',state,code,'cache',{},now)
        self.assertEqual(3,len(b.transitions));self.assertEqual(1,b.checks['node']['first_observed_ns'])
        self.assertEqual(4,b.checks['node']['last_change_ns'])
        now=time.monotonic_ns();a=SampleAssessment(lambda:2_000_000_000)
        a.inspect(TOPICS[0],dict(motion_state=0))
        self.assertIsNone(a.snapshot()[TOPICS[0]]['first_fresh_assessment_ns'])
        a.inspect(TOPICS[3],dict(header=dict(stamp=dict(sec=1,nanosec=0)),force=float('nan')))
        a.inspect(TOPICS[3],dict(header=dict(stamp=dict(sec=1,nanosec=0)),force=31.))
        row=a.snapshot()[TOPICS[3]]
        self.assertIn('nonfinite_observation',row['issues']);self.assertTrue(row['latest']['valid'])
        self.assertFalse(row['latest']['fresh']);self.assertIsNone(row['first_fresh_assessment_ns'])
        for epoch in (1,2):
            a.inspect(TOPICS[5],dict(data=json.dumps(dict(valid=True,controller_code=0,sdk_read_error=0,
                read_monotonic_ns=now,session_epoch=epoch))))
        self.assertIn('source_identity_changed',a.snapshot()[TOPICS[5]]['issues'])

    def test_explicit_deadlines_and_G1_permissions(self):
        self.assertEqual(250,bounded_deadline(250,100,1))
        self.assertEqual(200,bounded_deadline(1000,100,.0000001))
        p=dict(schema='lkc_passive_graph_v1',mode='isolated_fixture',domain=80,
            expected_node='passive_feedback_fixture',observation_s=10,graph_interval_s=1,
            initialization_s=5,close_s=2,total_s=20)
        with patch.dict(os.environ,dict(ROS_DOMAIN_ID='80',ROS_LOCALHOST_ONLY='1',JAKA_TEST_DOMAIN_ID='80'),clear=True):
            validate_plan(p)
            for changed in [dict(p,request={}),dict(p,total_s=10),dict(p,domain=66),dict(p,schema='lkc_readonly_run_v1')]:
                with self.assertRaises((ValueError,RuntimeError)):validate_plan(changed)

    def test_metadata_bounded_failure_and_drain_are_not_success(self):
        class Sink:
            def __init__(self):self.failed=threading.Event();self.entered=threading.Event();self.release=threading.Event()
            def write_evidence(self,event,fields):self.entered.set();self.release.wait(2);self.failed.set()
            def write_fault(self,*args):pass
        sink=Sink();streams=FeedbackStreams('test',lambda x:x,sink)
        try:
            streams.submit_evidence('start');self.assertTrue(sink.entered.wait(1))
            for i in range(129):streams.submit_evidence('graph',index=i)
            self.assertFalse(streams.healthy());self.assertGreater(streams.evidence_statistics()['dropped'],0)
            result=streams.close(.01)
            self.assertFalse(result['complete']);self.assertFalse(result['worker_joined'])
        finally:
            sink.release.set();streams._thread.join(2)
        self.assertFalse(streams._thread.is_alive())
        self.assertGreater(streams.evidence_statistics()['failed'],0)





class FeedbackTieringTests(unittest.TestCase):
    def inputs(self, critical_age=159_000_000, diagnostic_age=199_000_000):
        import socket
        from types import SimpleNamespace
        now=2_000_000_000
        identity=dict(host_id=socket.gethostname(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            reader_instance_id='reader',session_epoch=1)
        robot=dict(**identity,motion_state=0,power_state=1,servo_state=1,collision_state=0,
            read_start_monotonic_ns=now-critical_age,read_end_monotonic_ns=now-critical_age,
            safety_valid=True,feedback_sequence=1,controller_code=0,sdk_read_error=0)
        diagnostic=dict(**identity,read_monotonic_ns=now-diagnostic_age,sequence=1,valid=True,
            sdk_read_error=0,controller_code=0,motion_state=0,power_state=1,servo_state=1,collision_state=0)
        rows={}
        for topic in TOPICS:
            age=diagnostic_age if topic in (TOPICS[3],TOPICS[5]) else critical_age
            raw=dict(header=dict(stamp=dict(sec=1,nanosec=1_000_000_000-age),frame_id='jaka_user_frame_0'))
            if topic==TOPICS[0]:raw=robot
            if topic==TOPICS[4]:raw['header']['frame_id']='massage_tool_tip_world_aligned'
            if topic==TOPICS[5]:raw=dict(data=json.dumps(diagnostic))
            rows[topic]=SimpleNamespace(sequence=1,receive_ns=now-1_000_000,payload=raw)
        class Streams:
            def snapshot(self, topic, *, max_receive_age_ns, now_ns):
                row=rows.get(topic)
                return row if row and 0<=now_ns-row.receive_ns<=max_receive_age_ns else None
        return now,rows,Streams()

    def test_role_boundaries_and_negative_age(self):
        from feedback_policy import DEFAULT_POLICY as p
        for topic,role,limit in [(TOPICS[2],None,200_000_000),(TOPICS[3],None,200_000_000),
                (TOPICS[5],None,200_000_000),(TOPICS[3],'control',200_000_000),
                (TOPICS[5],'control',200_000_000)]:
            for age in (160_000_000,180_000_000,limit-1_000_000,limit,limit+1,-1):
                now,rows,_=self.inputs(critical_age=age,diagnostic_age=age)
                a=assess_sample(topic,rows[topic].payload,now,now_ns=now,role=role)
                self.assertEqual(0<=age<=limit,a['fresh'] is True,(topic,role,age,a))
                self.assertEqual(limit,a['effective_limit_ns'])
                expected_role=role or ('observation' if topic in (TOPICS[3],TOPICS[5]) else 'control')
                self.assertEqual(expected_role,a['role'])
        self.assertEqual(200_000_000,p.limit(TOPICS[3],'control'))

    def test_control_source_and_receipt_200ms_boundaries(self):
        from feedback_control_guard import ControlFeedbackGuard
        for age in (160_000_000,180_000_000,200_000_000,200_000_001):
            now,rows,streams=self.inputs(critical_age=age)
            self.assertEqual(age>200_000_000,bool(ControlFeedbackGuard().assess(
                streams,now,now_ns=now)['issues']),('source',age))
            now,rows,streams=self.inputs(critical_age=0)
            for row in rows.values(): row.receive_ns=now-age
            self.assertEqual(age>200_000_000,bool(ControlFeedbackGuard().assess(
                streams,now,now_ns=now)['issues']),('receipt',age))

    def test_observations_do_not_form_running_barrier(self):
        from feedback_control_guard import ControlFeedbackGuard
        for diagnostic_ms in (175,180,199,201):
            now,rows,streams=self.inputs(diagnostic_age=diagnostic_ms*1_000_000)
            guard=ControlFeedbackGuard()
            self.assertEqual([],guard.assess(streams,now,now_ns=now)['issues'])
            rows.pop(TOPICS[3]);rows.pop(TOPICS[5])
            self.assertEqual([],guard.assess(streams,now,now_ns=now)['issues'])
            self.assertTrue(guard.assess(streams,now,now_ns=now,preparing=True)['issues'])
        now,rows,streams=self.inputs(critical_age=200_000_001,diagnostic_age=1_000_000)
        self.assertTrue(ControlFeedbackGuard().assess(streams,now,now_ns=now)['issues'])

    def test_diagnostic_fault_and_identity_latch_with_independent_safety(self):
        from feedback_control_guard import ControlFeedbackGuard
        now,rows,streams=self.inputs()
        guard=ControlFeedbackGuard();self.assertEqual([],guard.assess(streams,now,now_ns=now)['issues'])
        d=json.loads(rows[TOPICS[5]].payload['data']);d['controller_code']=42
        guard.inspect(TOPICS[5],dict(data=json.dumps(d)))
        self.assertIn('explicit_controller_safety_fault',guard.assess(streams,now,now_ns=now)['issues'])
        guard=ControlFeedbackGuard();guard.assess(streams,now,now_ns=now)
        d['controller_code']=0;d['reader_instance_id']='restarted'
        guard.inspect(TOPICS[5],dict(data=json.dumps(d)))
        self.assertIn('safety_identity_changed',guard.assess(streams,now,now_ns=now)['issues'])

    def test_new_receipt_cannot_refresh_old_safety_read(self):
        from feedback_control_guard import ControlFeedbackGuard
        now,rows,streams=self.inputs(critical_age=201_000_000,diagnostic_age=0)
        rows[TOPICS[0]].receive_ns=now
        self.assertTrue(ControlFeedbackGuard().assess(streams,now,now_ns=now)['issues'])
        old=rows[TOPICS[0]].payload['read_start_monotonic_ns']
        self.assertEqual(now-201_000_000,old)

    def test_live_capture_precedes_actual_decision_clock(self):
        from feedback_control_guard import ControlFeedbackGuard
        from unittest.mock import patch
        now, rows, _ = self.inputs()
        captured = []
        class RacingStreams:
            def snapshot(self, topic, *, max_receive_age_ns, now_ns):
                captured.append(topic)
                row = rows[topic]
                row.receive_ns = now-5  # Arrived after the old pre-capture clock.
                return row if now_ns is None or now_ns >= row.receive_ns else None
        def clock():
            return now if len(captured) == len(TOPICS) else now-10
        with patch('feedback_control_guard.time.monotonic_ns', side_effect=clock):
            decision = ControlFeedbackGuard().assess(RacingStreams(), lambda: now)
        self.assertEqual([], decision['issues'])
        self.assertEqual(now, decision['decision_monotonic_ns'])
        self.assertEqual(5, decision['assessments_of_exact_snapshots'][TOPICS[1]]['receive_age_ns'])

    def test_diagnostic_history_200ms_still_retains_faults(self):
        from compliance_profile_client import DiagnosticHistory
        now,rows,_=self.inputs();d=json.loads(rows[TOPICS[5]].payload['data'])
        h=DiagnosticHistory();h.receive(d)
        d=dict(d,sequence=2,read_monotonic_ns=d['read_monotonic_ns']+200_000_000,controller_code=42)
        h.receive(d);self.assertEqual([],h.coverage_errors);self.assertEqual(1,len(h.faults))
        h.receive(dict(d,sequence=3,controller_code=0,read_monotonic_ns=d['read_monotonic_ns']+200_000_001))
        self.assertTrue(h.coverage_errors);self.assertEqual(1,len(h.faults))


if __name__ == "__main__":
    unittest.main()
