"""Small deterministic task-flow FSM for the web simulation."""
from dataclasses import dataclass, field


@dataclass
class TaskFSM:
    state: str = "OBSERVE"
    phase_id: int = 1
    completed_goals: list[str] = field(default_factory=list)
    history: list[dict] = field(default_factory=list)

    def apply(self, event: dict) -> dict:
        kind = event.get("type")
        allowed = {
            "OBSERVE": {"validated": "PLAN_PHASE", "invalid": "HELD_FOR_OPERATOR"},
            "PLAN_PHASE": {"planned": "PREPARE_PLAN", "needs_recovery": "PETOI_RECOVERY", "needs_refill": "PETOI_REFILL", "complete": "COMPLETE"},
            "PREPARE_PLAN": {"ready": "EXECUTE", "rejected": "HELD_FOR_OPERATOR"},
            "EXECUTE": {"push_done": "POST_PUSH_BARRIER", "phase_done": "VERIFY_UPDATE", "failure": "HELD_FOR_OPERATOR"},
            "POST_PUSH_BARRIER": {"clear": "EXECUTE", "off_line": "PETOI_RECOVERY", "timeout": "HELD_FOR_OPERATOR"},
            "PETOI_RECOVERY": {"recovered": "VERIFY_UPDATE", "blocked": "PETOI_RECOVERY", "timeout": "HELD_FOR_OPERATOR"},
            "PETOI_REFILL": {"refilled": "VERIFY_UPDATE", "timeout": "HELD_FOR_OPERATOR"},
            "VERIFY_UPDATE": {"verified": "PLAN_PHASE", "complete": "COMPLETE", "uncertain": "HELD_FOR_OPERATOR"},
            "HELD_FOR_OPERATOR": {"operator_ir_resume": "VERIFY_UPDATE"},
            "COMPLETE": {},
        }
        target = allowed.get(self.state, {}).get(kind)
        if target is None:
            return {"ok": False, "code": "INVALID_TRANSITION", "message": f"Event {kind!r} is not allowed from {self.state}"}
        if kind == "verified":
            self.completed_goals = list(dict.fromkeys(self.completed_goals + event.get("completed_goals", [])))
            self.phase_id = int(event.get("phase_id", self.phase_id))
        prior = self.state
        self.state = target
        record = {"from": prior, "event": kind, "to": target}
        self.history.append(record)
        return {"ok": True, "state": self.state, "phase_id": self.phase_id,
                "completed_goals": self.completed_goals, "history": self.history}
