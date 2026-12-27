"""Onboard control agents SDK and registry."""

from backend.agents.base import AGENT_REGISTRY, BaseAgent, create_agent, register_agent
from backend.agents.demo_autopilot import DemoAutopilotAgent
from backend.agents.external_hil import AlgoV1VisionAgent, AlgoV2VisionAgent, AlgoV3VisionAgent, ExternalHilAgent
from backend.agents.manual import ManualKeyboardAgent

__all__ = [
    "AGENT_REGISTRY",
    "BaseAgent",
    "create_agent",
    "register_agent",
    "AlgoV1VisionAgent",
    "AlgoV2VisionAgent",
    "AlgoV3VisionAgent",
    "DemoAutopilotAgent",
    "ExternalHilAgent",
    "ManualKeyboardAgent",
]
