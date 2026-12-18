"""Minimal BaseAgent contract and registry."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from backend.schema.models import ControlCommand


class BaseAgent(ABC):
    agent_id: str = "base"
    display_name: str = "Base Agent"
    description: str = ""

    def reset(self) -> None:
        pass

    @abstractmethod
    def step(self, dt: float) -> ControlCommand:
        """Compute velocity & steering command for the current simulation tick."""


@dataclass(frozen=True)
class AgentMeta:
    agent_id: str
    display_name: str
    description: str
    cls: type[BaseAgent]


AGENT_REGISTRY: dict[str, AgentMeta] = {}


def register_agent(cls: type[BaseAgent]) -> type[BaseAgent]:
    AGENT_REGISTRY[cls.agent_id] = AgentMeta(
        agent_id=cls.agent_id,
        display_name=cls.display_name,
        description=cls.description,
        cls=cls,
    )
    return cls


def create_agent(agent_id: str) -> BaseAgent:
    if agent_id not in AGENT_REGISTRY:
        raise KeyError(f"Unknown agent_id: {agent_id}. Available: {list(AGENT_REGISTRY)}")
    return AGENT_REGISTRY[agent_id].cls()
