"""Register the V2 devices without importing either motor SDK or probing hardware."""

from .devices import (
    PantheraV2DualFollower,
    PantheraV2DualFollowerConfig,
    PantheraV2DualLeader,
    PantheraV2DualLeaderConfig,
    PantheraV2Follower,
    PantheraV2FollowerConfig,
    PantheraV2Leader,
    PantheraV2LeaderConfig,
)

__all__ = [
    "PantheraV2DualFollower",
    "PantheraV2DualFollowerConfig",
    "PantheraV2DualLeader",
    "PantheraV2DualLeaderConfig",
    "PantheraV2Follower",
    "PantheraV2FollowerConfig",
    "PantheraV2Leader",
    "PantheraV2LeaderConfig",
]
