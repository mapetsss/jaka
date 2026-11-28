"""Pure R1 allowlist, authorization, single-use and state-evidence checks."""
import copy
import os
from pathlib import Path
import socket
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_readonly_client import SIGNALS, Slots, check_state, graph_complete, validate_plan
from feedback_discovery import bounded_deadline


def plan():
    return dict(schema='lkc_readonly_run_v1', mode='field', domain=66, expected_node='jaka_driver',
        service='/jaka_driver/native_force_control', request=dict(command=3, session_id=''),
        maximum_requests=3, request_slots_relative_s=[2,5,8], observation_s=10,
        future_wait_s=2, service_discovery_s=2, observer_deadline_s=30, _sha256='exact')


class R1Tests(unittest.TestCase):
    def test_discovery_wait_does_not_accept_unknown_or_duplicate_nodes(self):
        self.assertFalse(graph_complete([('client','/')], 'driver', 'client'))
        self.assertTrue(graph_complete([('driver','/'),('client','/')], 'driver', 'client'))
        for nodes in [[('driver','/'),('driver','/')], [('other','/')], [('driver','/elsewhere')]]:
            with self.assertRaises(RuntimeError):graph_complete(nodes, 'driver', 'client')

    def test_allowlist_matching_auth_and_no_protocol_widening(self):
        auth=dict(plan_sha256='exact', explicit_user_authorization=True,
                  scope='R1_STATE_only_max3_10s', source='this user turn')
        with patch.dict(os.environ, dict(ROS_DOMAIN_ID='66', ROS_LOCALHOST_ONLY='0'), clear=True):
            validate_plan(plan(), auth)
            for key, value in [('request',dict(command=1, session_id='')), ('request',dict(command=3,session_id='lease')),
                               ('maximum_requests',4), ('observation_s',20), ('future_wait_s',3),
                               ('service_discovery_s',10),('request_slots_relative_s',[2,2,8])]:
                bad=plan();bad[key]=value
                with self.assertRaises((ValueError,RuntimeError)):validate_plan(bad,auth)
            with self.assertRaises(RuntimeError):validate_plan(plan(),None)
            with self.assertRaises(RuntimeError):validate_plan(plan(),dict(auth,plan_sha256='old'))
        isolated=dict(plan(),mode='isolated_fixture',domain=80,expected_node='readonly_feedback_fixture')
        with patch.dict(os.environ, dict(ROS_DOMAIN_ID='80',ROS_LOCALHOST_ONLY='1'),clear=True):
            with self.assertRaises(RuntimeError):validate_plan(isolated,None)

    def test_startup_formal_future_clocks_and_earlier_outer_bound(self):
        outer=30_000_000_000
        startup_start=3_000_000_000
        self.assertEqual(5_000_000_000,bounded_deadline(outer,startup_start,2))
        formal_start=5_200_000_000
        formal_end=bounded_deadline(outer,formal_start,10)
        self.assertEqual(15_200_000_000,formal_end)
        self.assertEqual(7_200_000_000,formal_start+2_000_000_000)
        # A late future is clipped to the formal window, not granted another
        # complete two seconds past the observation/outer deadline.
        self.assertEqual(formal_end,bounded_deadline(formal_end,14_000_000_000,2))
        self.assertEqual(outer,bounded_deadline(outer,29_000_000_000,2))

    def test_single_inflight_and_unknown_never_resubmitted(self):
        s=Slots([2,5,8]);s.begin(0)
        for i in (0,1):
            with self.assertRaises(RuntimeError):s.begin(i)
        s.stopped=True
        with self.assertRaises(RuntimeError):s.begin(2)
        self.assertEqual('UNKNOWN_dispatch_may_have_happened',s.rows[0]['result'])
        self.assertEqual(['NOT_SENT','NOT_SENT'],[r['result'] for r in s.rows[1:]])
        s=Slots([2,5,8]);s.begin(0);s.received(0)
        with self.assertRaises(RuntimeError):s.begin(0)

    def test_invalid_active_nonfinite_identity_and_duplicate_batches(self):
        p=plan();p['expected_process']=dict(pid=123)
        b=dict(valid=True,mode_valid=True,force_enabled=False,session_id='',feedback_source='state_sdk',joints_valid=True,
            signal_names=SIGNALS, signal_start_monotonic_ns=[10]*9,signal_end_monotonic_ns=[20]*9,signal_error_codes=[0]*9,
            host_id=socket.gethostname(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            start_monotonic_ns=10,end_monotonic_ns=20,reader_instance_id='boot/123/start',batch_id=1)
        r=dict(success=True,error_code=0,mode_valid=True,force_control_enabled=False,session_id='',motion_active=False,
               faulted=False,stopping=False,release_active=False,recovery_required=False,read_batch=b,response_send_monotonic_ns=22)
        self.assertFalse(check_state(r,30,p)['strict'])
        with self.assertRaises(RuntimeError):check_state(r,30,p,b)
        for name,value in [('force_control_enabled',True),('motion_active',True),('session_id','leased'),('success',False),('response_send_monotonic_ns',31)]:
            with self.assertRaises(RuntimeError):check_state(dict(r,**{name:value}),30,p)
        for name,value in [('valid',False),('host_id','other-host'),('reader_instance_id','boot/999/x'),('signal_error_codes',[0]*8+[-3]),('end_monotonic_ns',float('nan'))]:
            q=copy.deepcopy(r);q['read_batch'][name]=value
            with self.assertRaises(RuntimeError):check_state(q,30,p)


if __name__=='__main__':unittest.main()
