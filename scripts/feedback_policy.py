"""Consumer roles for host feedback. Limits do not refresh source timestamps."""
from dataclasses import dataclass
VERSION = 'feedback-unified-200-v1'
CONTROL_NS = 200_000_000
OBSERVATION_NS = 200_000_000
STATE_RESPONSE_WAIT_NS = 200_000_000

@dataclass(frozen=True)
class FeedbackPolicy:
    control_ns: int = CONTROL_NS
    observation_ns: int = OBSERVATION_NS
    state_response_wait_ns: int = STATE_RESPONSE_WAIT_NS
    version: str = VERSION

    @staticmethod
    def role_for(topic, role=None):
        if role in ('control', 'observation'): return role
        return 'observation' if topic.endswith(('/wrench', '/controller_diagnostics')) else 'control'

    def limit(self, topic, role=None):
        return self.observation_ns if self.role_for(topic, role) == 'observation' else self.control_ns

    @staticmethod
    def accepts(age, limit):
        return age is not None and 0 <= age <= limit

DEFAULT_POLICY = FeedbackPolicy()
# Independent historical R1 clients retain their reviewed, frozen semantics.
LEGACY_150_POLICY = FeedbackPolicy(150_000_000, 150_000_000, 150_000_000, 'legacy-r1-150')
