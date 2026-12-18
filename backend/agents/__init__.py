"""Onboard control agents SDK and registry (currently minimal ManualKeyboardAgent)."""

from backend.agents.base import AGENT_REGISTRY, BaseAgent, create_agent, register_agent
from backend.agents.manual import ManualKeyboardAgent

__all__ = [
    "AGENT_REGISTRY",
    "BaseAgent",
    "create_agent",
    "register_agent",
    "ManualKeyboardAgent",
]
