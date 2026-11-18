"""Explicit collision settings for the contact-region development phase.

These profiles change planning conservatism, never simulation physics. The
relaxed profile removes the added free-ray gate and obstacle dilation; basic
MoveIt collision checks, joint limits and complete approach/lift checks stay.
"""
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class CollisionProfile:
    name: str
    minimum_corridor_free: float
    environment_padding_m: float

    def apply(self, controller):
        controller.minimum_corridor_free = self.minimum_corridor_free
        controller.environment_padding = self.environment_padding_m
        controller.collision_profile = self.name

    def as_dict(self):
        return dict(asdict(self), corridor_gate_enabled=self.minimum_corridor_free > 0,
                    known_geometry_collision_check=True, physical_contacts=True)


PROFILES = {
    "observed_geometry_only": CollisionProfile("observed_geometry_only", 0.0, 0.0),
    "strict_depth_evidence": CollisionProfile("strict_depth_evidence", 0.90, 0.0075),
}


def configure_collision_profile(controller, name):
    profile = PROFILES[name]
    profile.apply(controller)
    return profile.as_dict()
