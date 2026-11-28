#!/usr/bin/env python3
"""Six-topic scheduling/cache fixture. No SDK, service calls, or device domain."""
import json
import os
from pathlib import Path
import runpy
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts'))
from demo_run_record import RunRecord, process_inventory
from feedback_topic_observer import FeedbackTopicObserver
from feedback_streams import TOPICS


def wait_for(check, seconds=4):
    until = time.monotonic()+seconds
    while time.monotonic() < until:
        if check():
            return
        time.sleep(.01)
    raise AssertionError('bounded fixture wait expired')


def main(output):
    out = Path(output)
    out.mkdir(exist_ok=False)
    before = process_inventory()
    threads_before = {t.ident for t in threading.enumerate()}
    isolate = runpy.run_path(str(ROOT/'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    occupied = sorted(isolate['occupied_domains']())
    domain = isolate['prepare_test_domain']()  # BEFORE importing/initializing ROS.
    os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    assert domain not in occupied and domain not in (0, 66)
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    (out/'preflight.json').write_text(json.dumps(dict(domain=domain,
        localhost_only='1', occupied_domains=occupied, processes=before), indent=2))

    import rclpy
    from geometry_msgs.msg import TwistStamped, WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from massage_msgs.msg import RobotMsg
    rclpy.init(args=[])
    publisher = rclpy.create_node('feedback_fixture_publisher')
    kinds = (RobotMsg, TwistStamped, JointState, WrenchStamped, WrenchStamped, String)
    pubs = [publisher.create_publisher(kind, topic, 100) for topic, kind in zip(TOPICS, kinds)]
    observers = []
    results = []
    try:
        for capacity in (1, 5):
            record = RunRecord(out)
            node = rclpy.create_node('feedback_fixture_observer')
            observer = FeedbackTopicObserver(node, record, capacity=capacity,
                source_identity=dict(synthetic=True, domain=domain,
                                     expected_node=publisher.get_name()))
            observers.append(observer)
            gate, entered = threading.Event(), threading.Event()
            capture = observer.streams.capture_owned

            def blocked_capture(topic, message, **kwargs):
                if topic == TOPICS[0] and not entered.is_set():
                    entered.set()
                    if not gate.wait(4):
                        raise RuntimeError('fixture gate not released')
                capture(topic, message, **kwargs)

            observer.streams.capture_owned = blocked_capture
            closed = None
            try:
                wait_for(lambda: all(p.get_subscription_count() == 1 for p in pubs))
                nodes = publisher.get_node_names_and_namespaces()
                assert set(nodes) == {(publisher.get_name(), '/'), (node.get_name(), '/')}, nodes
                assert len(nodes) == 2
                for topic in TOPICS:
                    owners = node.get_publishers_info_by_topic(topic)
                    assert len(owners) == 1 and owners[0].node_name == publisher.get_name()
                assert len({id(g) for g in observer.groups}) == 6
                assert observer.executor._executor._max_workers == 7

                def publish(index, include_world=True):
                    stamp = publisher.get_clock().now().to_msg()
                    for i, (pub, kind) in enumerate(zip(pubs, kinds)):
                        if i == 4 and not include_world:
                            continue
                        msg = kind()
                        if hasattr(msg, 'header'):
                            msg.header.stamp = stamp
                            msg.header.frame_id = 'synthetic_frame'
                        if isinstance(msg, WrenchStamped):
                            msg.wrench.force.x = float(index)
                            msg.wrench.force.y = 2.
                            msg.wrench.force.z = 31.
                            msg.wrench.torque.x = .01
                            msg.wrench.torque.y = .02
                            msg.wrench.torque.z = .04
                        if isinstance(msg, String):
                            msg.data = json.dumps(dict(synthetic_index=index))
                        pub.publish(msg)

                publish(1)
                wait_for(entered.is_set)
                wait_for(lambda: all(observer.statistics()[t]['received'] > 0 for t in TOPICS[1:]))
                assert observer.statistics()[TOPICS[0]]['received'] == 0
                independent_counts = {t: observer.statistics()[t]['received'] for t in TOPICS[1:]}
                gate.set()
                wait_for(lambda: observer.statistics()[TOPICS[0]]['received'] > 0)
                for index in range(2, 9):
                    publish(index)
                    wait_for(lambda: observer.streams.snapshot(TOPICS[3]).payload['wrench']['force']['x'] == index)
                previous = observer.streams.snapshot(TOPICS[3],
                    predicate=lambda s: s.payload['wrench']['force']['x'] == 7.)
                assert (previous is not None) == (capacity == 5)
                latest = observer.streams.snapshot(TOPICS[3])
                assert latest.payload['wrench']['force']['z'] == 31.
                assert latest.payload['wrench']['torque']['z'] == .04
                try:
                    latest.payload['wrench']['force']['x'] = -1
                    raise AssertionError('mutable snapshot')
                except TypeError:
                    pass

                # Candidate-only optional world publication pause. Other streams
                # continue. This is NOT a switch implemented in the real driver.
                wait_for(lambda: observer.streams.snapshot(TOPICS[4]).payload['wrench']['force']['x'] == 8.)
                world_count = observer.statistics()[TOPICS[4]]['received']
                time.sleep(.07)
                publish(9, include_world=False)
                wait_for(lambda: observer.streams.snapshot(TOPICS[3]).payload['wrench']['force']['x'] == 9.)
                assert observer.statistics()[TOPICS[4]]['received'] == world_count
                assert observer.streams.snapshot(TOPICS[4], max_receive_age_ns=50_000_000) is None
                # Simulate a subscriber leaving/rejoining while publication paused.
                node.destroy_subscription(observer.subscriptions[4])
                observer.subscriptions[4] = node.create_subscription(WrenchStamped,
                    TOPICS[4], observer.receive_world_wrench,
                    __import__('rclpy.qos', fromlist=['qos_profile_sensor_data']).qos_profile_sensor_data,
                    callback_group=observer.groups[4])
                wait_for(lambda: pubs[4].get_subscription_count() == 1)
                publish(10)
                wait_for(lambda: observer.streams.snapshot(TOPICS[4]).payload['wrench']['force']['x'] == 10.)
                observer.require_healthy()
            finally:
                gate.set()
                closed = observer.close(3)
                if closed['executor_closed']:
                    node.destroy_node()
                if closed['worker_joined']:
                    record.close()
                (out/f'capacity{capacity}-shutdown.json').write_text(json.dumps(closed, indent=2))
            assert closed['complete'], closed
            results.append(dict(capacity=capacity, record_path=str(record.path),
                blocked_robot_other_five_received=independent_counts,
                optional_world_pause_and_resubscribe=True, complete=True))
    finally:
        publisher.destroy_node()
        rclpy.try_shutdown()
        (out/'processes-after.json').write_text(json.dumps(process_inventory(), indent=2))
    remaining = [dict(name=t.name, daemon=t.daemon) for t in threading.enumerate()
                 if t.ident not in threads_before]
    result = dict(synthetic_only=True, device_commands=0, domain=domain,
                  results=results, new_threads_remaining=remaining)
    (out/'RESULTS.json').write_text(json.dumps(result, indent=2))
    assert not remaining, remaining
    print(json.dumps(result))


if __name__ == '__main__':
    main(sys.argv[1])
