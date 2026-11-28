"""Layered local DDS evidence; imports do not initialize ROS or access an SDK."""
import copy
import json
import socket
import threading
import time
from pathlib import Path

from feedback_streams import TOPICS, has_nonfinite

SERVICE = '/jaka_driver/native_force_control'
TYPES = dict(zip(TOPICS, ('massage_msgs/msg/RobotMsg', 'geometry_msgs/msg/TwistStamped',
    'sensor_msgs/msg/JointState', 'geometry_msgs/msg/WrenchStamped',
    'geometry_msgs/msg/WrenchStamped', 'std_msgs/msg/String')))
from feedback_policy import DEFAULT_POLICY
FRESH_NS = DEFAULT_POLICY.control_ns  # compatibility alias for control-only callers


class EvidenceBook:
    """One current check per key, append-only transitions, no mirrored bool state."""
    def __init__(self):
        self.checks = {}
        self.transitions = []

    def put(self, key, state, code, source, detail, now):
        assert state in ('waiting', 'ready', 'invalid', 'unsupported')
        old = self.checks.get(key)
        changed = old is None or (old['status'], old['reason_code']) != (state, code)
        row = dict(status=state, reason_code=code, source=source, detail=detail,
            first_observed_ns=old['first_observed_ns'] if old else now,
            state_since_ns=now if changed else old['state_since_ns'],
            last_change_ns=now if changed else old['last_change_ns'], last_observed_ns=now)
        self.checks[key] = row
        if changed:
            self.transitions.append(dict(check=key, **copy.deepcopy(row)))
        return row

    def summary(self, required=None):
        unmet = [dict(check=k, **v) for k, v in self.checks.items()
                 if v['status'] != 'ready' and (required is None or k in required)]
        return dict(unmet=copy.deepcopy(unmet), first_blocking=copy.deepcopy(unmet[0]) if unmet else None)


def qos_dict(qos):
    result = {}
    for key in ('reliability', 'durability', 'history', 'depth', 'deadline', 'lifespan',
                'liveliness', 'liveliness_lease_duration', 'avoid_ros_namespace_conventions'):
        value = getattr(qos, key, None)
        result[key] = (value.nanoseconds if hasattr(value, 'nanoseconds') else
                       value.name if hasattr(value, 'name') else value)
    return result


def local_graph(node, observer):
    """Node cache APIs only. Publisher discovery is NOT a matched count."""
    from rclpy.qos import qos_check_compatible
    result = dict(nodes=[], services=[], owners=[], topics={}, errors=[])
    try:
        result['nodes'] = [dict(name=n, namespace=ns) for n, ns in node.get_node_names_and_namespaces()]
    except Exception as error:
        result['errors'].append(dict(api='node_names', error=str(error)))
    try:
        result['services'] = [dict(name=n, types=types) for n, types in node.get_service_names_and_types()]
    except Exception as error:
        result['errors'].append(dict(api='service_names', error=str(error)))
    for entry in result['nodes']:
        try:
            for name, types in node.get_service_names_and_types_by_node(entry['name'], entry['namespace']):
                if name == SERVICE:
                    result['owners'].append(dict(**entry, types=types))
        except Exception as error:
            result['errors'].append(dict(api='service_owner', node=entry, error=str(error)))
    for topic, sub in zip(TOPICS, observer.subscriptions):
        row = dict(publishers=[], subscription_qos=qos_dict(sub.qos_profile),
            matched_count=None, matched_status='unsupported',
            matched_source='public Subscription.get_publisher_count unavailable',
            incompatible_event_support=observer.qos_event_support[topic])
        try:
            for endpoint in node.get_publishers_info_by_topic(topic):
                compat, why = qos_check_compatible(endpoint.qos_profile, sub.qos_profile)
                row['publishers'].append(dict(name=endpoint.node_name, namespace=endpoint.node_namespace,
                    type=endpoint.topic_type, endpoint_type=endpoint.endpoint_type.name,
                    gid=bytes(endpoint.endpoint_gid).hex(), qos=qos_dict(endpoint.qos_profile),
                    qos_compatibility=compat.name, qos_reason=why))
        except Exception as error:
            row['query_error'] = str(error)
        # Do not use Node.count_publishers (a graph count) as a substitute.
        getter = getattr(sub, 'get_publisher_count', None)
        if getter:
            try:
                row.update(matched_count=getter(), matched_status='available',
                           matched_source='Subscription.get_publisher_count')
            except Exception as error:
                row['matched_source'] = 'API failed: '+str(error)
        result['topics'][topic] = row
    return result


def assess_sample(topic, raw, ros_now_ns, *, now_ns=None, policy=DEFAULT_POLICY, role=None):
    """Assess this exact decoded delivery outside callbacks and the recorder cache.

    Callers bind identity/source separately and pass one decision clock pair.
    ROS header times remain publisher host proxies; RobotMsg has no source time.
    """
    now=time.monotonic_ns() if now_ns is None else now_ns
    limit = policy.limit(topic, role)
    issues = ['nonfinite_observation'] if has_nonfinite(raw) else []
    source_ns = age = None
    clock = 'unavailable'
    fresh = None
    identity = None
    if topic == TOPICS[5]:
        try:
            d = json.loads(raw['data'])
            if not d.get('valid') or d.get('controller_code') or d.get('sdk_read_error'):
                issues.append('controller_diagnostic_fault')
            source_ns = d.get('read_monotonic_ns')
            clock = 'same_host_diagnostic_monotonic_not_hardware'
            identity = {k:d[k] for k in ('host_id', 'boot_id', 'reader_instance_id', 'session_epoch') if k in d}
            same_host = d.get('host_id') == socket.gethostname() and d.get('boot_id') == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            if same_host and type(source_ns) is int and 0 < source_ns <= now:
                age = now-source_ns
                fresh = age <= limit
            elif same_host:
                issues.append('invalid_source_clock')
            else:
                clock = 'unavailable_without_same_host_boot_identity'
                if 'host_id' in d or 'boot_id' in d: issues.append('source_identity_changed')
        except (ValueError, TypeError, KeyError):
            issues.append('malformed_diagnostic')
    elif topic == TOPICS[0] and policy.version != 'legacy-r1-150' and 'read_start_monotonic_ns' in raw:
        source_ns = raw['read_start_monotonic_ns']
        clock = 'same_host_serialized_safety_read_not_hardware'
        identity = {k: raw.get(k) for k in ('host_id', 'boot_id', 'reader_instance_id', 'session_epoch')}
        same_host = raw.get('host_id') == socket.gethostname() and raw.get('boot_id') == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        end = raw.get('read_end_monotonic_ns')
        if (same_host and raw.get('reader_instance_id') and raw.get('session_epoch', 0) > 0 and
                raw.get('feedback_sequence', 0) > 0 and type(source_ns) is int and type(end) is int and
                0 < source_ns <= end <= now):
            age = now-source_ns
            fresh = policy.accepts(age, limit)
        else:
            issues.append('invalid_safety_source_identity_or_clock')
        if not raw.get('safety_valid') or raw.get('sdk_read_error') or raw.get('controller_code'):
            issues.append('robot_safety_read_fault')
    elif 'header' in raw:
        stamp = raw['header']['stamp']
        source_ns = stamp['sec']*1_000_000_000+stamp['nanosec']
        clock = 'publisher_ROS_header_not_hardware'
        age = ros_now_ns-source_ns
        if source_ns > 0 and age >= 0:
            fresh = age <= limit
        else:
            issues.append('invalid_source_clock')
    return dict(policy_version=policy.version, role=policy.role_for(topic, role), effective_limit_ns=limit,
        assessed_ns=now, valid=not issues, fresh=fresh, source_ns=source_ns,
        source_age_ns=age, source_clock=clock, issues=list(set(issues)), identity=identity)


class SampleAssessment:
    """Runs on the existing record worker, never in intake callbacks.

    First-valid/fresh times mean first *assessment* of decoded content. Source
    age uses diagnostic host monotonic or publisher ROS header time, never a
    fabricated hardware timestamp. RobotMsg has no source time.
    """
    def __init__(self, ros_now_ns, policy=DEFAULT_POLICY):
        self.policy = policy
        self.ros_now_ns = ros_now_ns
        self._lock = threading.Lock()
        self._rows = {t: dict(first_valid_assessment_ns=None, first_fresh_assessment_ns=None,
            latest=None, issues={}, identity=None) for t in TOPICS}

    def inspect(self, topic, raw):
        assessment=assess_sample(topic,raw,self.ros_now_ns(),policy=self.policy)
        now=assessment['assessed_ns']; identity=assessment.pop('identity')
        issues=assessment['issues']; fresh=assessment['fresh']
        with self._lock:
            row = self._rows[topic]
            if identity:
                if row['identity'] is not None and identity != row['identity']:
                    issues.append('source_identity_changed')
                elif row['identity'] is None:
                    row['identity'] = identity
            valid = not issues
            if valid and row['first_valid_assessment_ns'] is None:
                row['first_valid_assessment_ns'] = now
            if valid and fresh is True and row['first_fresh_assessment_ns'] is None:
                row['first_fresh_assessment_ns'] = now
            for issue in set(issues):
                row['issues'][issue] = row['issues'].get(issue, 0)+1
            assessment.update(valid=valid, issues=list(set(issues)))
            row['latest'] = assessment
        return issues

    def snapshot(self):
        with self._lock:
            return copy.deepcopy(self._rows)


class DiscoveryEvidence:
    def __init__(self, expected, own, *, discovery_s=5.0, first_feedback_s=3.0, strict_passive_nodes=True, policy=DEFAULT_POLICY):
        self.policy = policy
        self.expected, self.own = expected, own
        self.book = EvidenceBook()
        self.first = dict(expected_node_ns=None, STATE_endpoint_ns=None,
            topics={t:dict(publisher_ns=None, matched_ns=None, confirmed_ns=None) for t in TOPICS})
        self._gids = {}
        self._started_ns = None
        self._discovery_ns = int(discovery_s * 1e9)
        if self._discovery_ns <= 0: raise ValueError("discovery_s must be positive")
        self._first_feedback_ns = int(first_feedback_s*1e9)
        if self._first_feedback_ns <= 0: raise ValueError("first_feedback_s must be positive")
        self._strict_nodes = strict_passive_nodes
        self._identity_faults = set()

    def evaluate(self, graph, stats, assessments, *, now, executor_ok, recording_ok):
        if self._started_ns is None: self._started_ns = now
        expired = now >= self._started_ns + self._discovery_ns
        start = len(self.book.transitions)
        fatal = []
        def put(key, state, code, source, detail):
            self.book.put(key, state, code, source, detail, now)
        pairs = [(n['name'], n['namespace']) for n in graph['nodes']]
        foreign = set(pairs)-{(self.expected,'/'),(self.own,'/')}
        invalid_nodes = (self._strict_nodes and bool(foreign)) or pairs.count((self.expected, "/")) > 1 or (self._strict_nodes and len(set(pairs)) != len(pairs))
        expected_seen = (self.expected,'/') in pairs
        if expected_seen and self.first['expected_node_ns'] is None:self.first['expected_node_ns']=now
        put('nodes', 'invalid' if invalid_nodes else 'ready' if expected_seen else 'waiting',
            'FOREIGN_OR_DUPLICATE_NODE' if invalid_nodes else 'EXPECTED_NODE_FOUND' if expected_seen else 'EXPECTED_NODE_ABSENT',
            'node_cached_graph', graph['nodes'])
        if invalid_nodes:fatal.append('FOREIGN_OR_DUPLICATE_NODE')
        owners = graph['owners']
        service_found = any(x['name']==SERVICE for x in graph['services'])
        bad_service_type = any(x['name']==SERVICE and x.get('types')!=['massage_msgs/srv/NativeForceControl'] for x in graph['services'])
        bad_owner = bad_service_type or any(o['name']!=self.expected or o['namespace']!='/' or
            o['types']!=['massage_msgs/srv/NativeForceControl'] for o in owners) or len(owners)>1
        if service_found and self.first['STATE_endpoint_ns'] is None:self.first['STATE_endpoint_ns']=now
        service_expired=expired and not owners
        put('service_graph', 'invalid' if bad_owner or service_expired else 'ready' if owners else 'waiting',
            'ILLEGAL_STATE_ENDPOINT' if bad_owner else 'STATE_ENDPOINT_FOUND' if owners else 'STATE_IDENTITY_DEADLINE' if service_expired else 'STATE_ENDPOINT_IDENTITY_PENDING' if service_found else 'STATE_ENDPOINT_ABSENT',
            'cached_service_names_and_types_by_node_no_request', owners)
        if bad_owner:self._identity_faults.add('ILLEGAL_STATE_ENDPOINT')
        if service_expired:self._identity_faults.add('STATE_IDENTITY_DEADLINE')
        put('graph_queries', 'waiting' if graph.get('errors') else 'ready',
            'GRAPH_QUERY_INCOMPLETE' if graph.get('errors') else 'GRAPH_QUERIES_COMPLETE',
            'local_cache_API',graph.get('errors',[]))
        put('executor', 'ready' if executor_ok else 'invalid',
            'EXECUTOR_RUNNING' if executor_ok else 'EXECUTOR_FAILED', 'observer_thread_and_spin_error', {})
        put('recording', 'ready' if recording_ok else 'invalid',
            'RECORDING_HEALTHY' if recording_ok else 'RECORDING_FAILED', 'bounded_queues_RunRecord', {})
        if not executor_ok:fatal.append('EXECUTOR_FAILED')
        if not recording_ok:fatal.append('RECORDING_FAILED')
        for topic in TOPICS:
            g=graph['topics'][topic]; pubs=g['publishers']; s=stats[topic]; a=assessments[topic]
            prefix=topic+'/'
            unresolved=any(x['name']=='_NODE_NAME_UNKNOWN_' or x['namespace']=='_NODE_NAMESPACE_UNKNOWN_' for x in pubs)
            known_foreign = any(not (x['name']=='_NODE_NAME_UNKNOWN_' or
                x['namespace']=='_NODE_NAMESPACE_UNKNOWN_') and
                (x['name'],x['namespace'])!=(self.expected,'/') for x in pubs)
            illegal = len(pubs)>1 or known_foreign
            wrong_type = any(x['type']!=TYPES[topic] for x in pubs)
            gids=tuple(sorted(x['gid'] for x in pubs))
            confirmed = bool(pubs) and not unresolved and not illegal and not wrong_type
            changed = topic in self._gids and (not confirmed or self._gids[topic]!=gids)
            if confirmed and topic not in self._gids:
                self._gids[topic]=gids
                self.first["topics"][topic]["confirmed_ns"]=now
            if pubs and self.first['topics'][topic]['publisher_ns'] is None:self.first['topics'][topic]['publisher_ns']=now
            code = ('FOREIGN_OR_DUPLICATE_PUBLISHER' if illegal else
                'PUBLISHER_IDENTITY_CHANGED' if changed else
                'UNRESOLVED_PUBLISHER_DEADLINE' if unresolved and expired else
                'PUBLISHER_IDENTITY_PENDING' if unresolved else
                'PUBLISHER_FOUND' if confirmed else
                'PUBLISHER_ABSENT_DEADLINE' if expired else 'PUBLISHER_ABSENT')
            invalid = illegal or changed or (expired and not confirmed)
            if invalid: self._identity_faults.add(code)
            put(prefix+'publisher', 'invalid' if invalid else 'ready' if confirmed else 'waiting',
                code, 'publisher_endpoint_graph', dict(**g, data_quarantined=not confirmed or bool(self._identity_faults)))
            if invalid:fatal.append(code)
            put(prefix+'type', 'invalid' if wrong_type else 'ready' if pubs else 'waiting',
                'ILLEGAL_TOPIC_TYPE' if wrong_type else 'TYPE_NAME_MATCHES' if pubs else 'TYPE_UNOBSERVED',
                'endpoint_type_name_not_typesupport_proof',dict(expected=TYPES[topic]))
            if wrong_type:
                self._identity_faults.add('ILLEGAL_TOPIC_TYPE')
                fatal.append('ILLEGAL_TOPIC_TYPE')
            incompatible = any(x['qos_compatibility']=='ERROR' for x in pubs) or s['event_counts'].get('qos_incompatible_event',0)>0
            warning = any(x['qos_compatibility']=='WARNING' for x in pubs)
            put(prefix+'qos', 'invalid' if incompatible else 'unsupported' if warning else 'ready' if pubs else 'waiting',
                'QOS_INCOMPATIBLE' if incompatible else 'QOS_UNDETERMINED' if warning else
                'QOS_COMPATIBLE_PREDICTION' if pubs else 'QOS_UNOBSERVED','qos_check_compatible_and_optional_events',
                dict(events=s['event_counts'].get('qos_incompatible_event',0),subscription=g['subscription_qos']))
            matched=g['matched_count']
            if matched and self.first['topics'][topic]['matched_ns'] is None:self.first['topics'][topic]['matched_ns']=now
            put(prefix+'matched','unsupported' if matched is None else 'ready' if matched>0 else 'waiting',
                'MATCH_COUNT_UNAVAILABLE' if matched is None else 'MATCHED_PUBLISHER' if matched>0 else 'NO_MATCHED_PUBLISHER',
                g['matched_source'],dict(count=matched))
            admitted_at=self.first['topics'][topic]['confirmed_ns']
            admitted=confirmed and not self._identity_faults and admitted_at is not None and s['last_ns'] is not None and s['last_ns']>=admitted_at
            packet_expired=admitted_at is not None and now>=admitted_at+self._first_feedback_ns and not admitted
            put(prefix+'admission','invalid' if packet_expired else 'ready' if admitted else 'waiting',
                'FIRST_FEEDBACK_DEADLINE' if packet_expired else 'POST_BINDING_DELIVERY' if admitted else 'DATA_QUARANTINED',
                'graph_binding_then_new_callback',dict(confirmed_ns=admitted_at,deadline_ns=admitted_at+self._first_feedback_ns if admitted_at is not None else None))
            if packet_expired:self._identity_faults.add('FIRST_FEEDBACK_DEADLINE');fatal.append('FIRST_FEEDBACK_DEADLINE')
            put(prefix+'callback','ready' if s['received'] else 'waiting',
                'CALLBACK_RECEIVED' if s['received'] else 'MATCHED_NO_CALLBACK' if matched else 'NO_CALLBACK_OBSERVED',
                'capture_owned_callback_entry',dict(received=s['received'],first_ns=s['first_ns']))
            limit=self.policy.limit(topic)
            age=now-s['last_ns'] if s['last_ns'] is not None else None
            receive_fresh=age is not None and 0<=age<=limit
            put(prefix+'receive_age','ready' if receive_fresh else 'waiting',
                'HOST_RECEIPT_WITHIN_ROLE_LIMIT' if receive_fresh else 'HOST_RECEIPT_OLDER_ROLE_LIMIT' if age is not None else 'NO_RECEIPT_AGE',
                'host_callback_monotonic_not_hardware',dict(age_ns=age,effective_limit_ns=limit,policy_version=self.policy.version))
            latest=a['latest'];valid=latest is not None and latest['valid']
            put(prefix+'content','waiting' if latest is None else 'ready' if valid else 'invalid',
                'CONTENT_UNASSESSED' if latest is None else 'CONTENT_VALID' if valid else 'CONTENT_INVALID',
                'existing_record_worker_inspector',a)
            fresh_age=None
            if latest and latest['source_age_ns'] is not None:
                fresh_age=latest['source_age_ns']+now-latest['assessed_ns']
            fresh=valid and latest['fresh'] is not None and fresh_age is not None and 0<=fresh_age<=limit
            put(prefix+'source_freshness', 'waiting' if latest is None else 'unsupported' if latest['fresh'] is None else 'ready' if fresh else 'waiting',
                'SOURCE_TIME_UNOBSERVED' if latest is None else 'SOURCE_TIME_UNAVAILABLE' if latest['fresh'] is None else
                'SOURCE_WITHIN_ROLE_LIMIT' if fresh else 'SOURCE_NOT_FRESH', 'decoded_source_clock_not_hardware',dict(age_ns=fresh_age,effective_limit_ns=limit,policy_version=self.policy.version))
            if a['issues'].get('source_identity_changed',0):fatal.append('SOURCE_IDENTITY_CHANGED')
        return dict(at_monotonic_ns=now,graph=graph,checks=copy.deepcopy(self.book.checks),
            transitions=copy.deepcopy(self.book.transitions[start:]), first=copy.deepcopy(self.first),
            streams=stats,assessments=assessments,fatal_codes=sorted(set(fatal) | self._identity_faults),
            discovery_deadline_ns=self._started_ns+self._discovery_ns,
            sources_confirmed=not self._identity_faults and len(self._gids)==len(TOPICS) and all(
                self.book.checks[t+"/publisher"]["status"]=="ready" for t in TOPICS),
            **self.book.summary())


def bounded_deadline(outer_ns, start_ns, budget_s):
    return min(outer_ns,start_ns+int(budget_s*1e9))
