"""Onboard control agents SDK and registry."""

from backend.agents.base import AGENT_REGISTRY, BaseAgent, create_agent, register_agent
from backend.agents.baseline_vision import PureVisionBaselineAgent
from backend.agents.fused_tof_imu import FusedVisionTofImuAgent
from backend.agents.manual import ManualKeyboardAgent

__all__ = [
    "AGENT_REGISTRY",
    "BaseAgent",
    "create_agent",
    "register_agent",
    "PureVisionBaselineAgent",
    "FusedVisionTofImuAgent",
    "ManualKeyboardAgent",
]
