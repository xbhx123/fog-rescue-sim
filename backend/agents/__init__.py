"""Onboard control agents SDK and registry."""

from backend.agents.base import AGENT_REGISTRY, BaseAgent, create_agent, register_agent
from backend.agents.demo_autopilot import DemoAutopilotAgent
from backend.agents.manual import ManualKeyboardAgent

__all__ = [
    "AGENT_REGISTRY",
    "BaseAgent",
    "create_agent",
    "register_agent",
    "DemoAutopilotAgent",
    "ManualKeyboardAgent",
]
