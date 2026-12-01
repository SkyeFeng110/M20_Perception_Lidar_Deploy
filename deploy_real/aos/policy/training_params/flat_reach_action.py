"""Apply longitudinal wheel workspace limits before issuing M20 PD targets."""
import torch
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction

from rl_training.flat_reach import flat_scan, limit_hip_target, outward_target_ceiling


class FlatReachLimiter:
    def __init__(self, term):
        legs = ("fl", "fr", "hl", "hr")
        self.hips = [term._joint_names.index(f"{leg}_hipy_joint") for leg in legs]
        self.knees = [term._joint_names.index(f"{leg}_knee_joint") for leg in legs]
        self.hip_ids = [term._joint_ids[i] for i in self.hips]
        self.knee_ids = [term._joint_ids[i] for i in self.knees]
        scanner = term._env.scene.sensors["v10_pgtt_scanner"]
        self.corridor = torch.nonzero(scanner.ray_starts[0, :, 1].abs() <= 0.45).flatten()
        if not self.corridor.numel():
            raise ValueError("No M20 terrain rays in wheel corridor")
        self.direction = term.raw_actions.new_tensor([1, 1, -1, -1])
        limits = term._asset.root_physx_view.get_dof_limits()[:, term._joint_ids].to(term.device)
        # Working-range tasks narrow the servo commands inside the physical stops.
        if term.cfg.clip is not None:
            limits = torch.stack((torch.maximum(limits[..., 0], term._clip[..., 0]),
                                  torch.minimum(limits[..., 1], term._clip[..., 1])), dim=-1)
        self.hip_low, self.hip_high = limits[:, self.hips].unbind(-1)
        self.knee_low, self.knee_high = limits[:, self.knees].unbind(-1)
        # With the knee held fixed, placing the wheel under its hip must always be feasible.
        if not ((self.knee_low > -torch.pi) & (self.knee_high < torch.pi)
                & (self.hip_low <= -self.knee_high / 2)
                & (self.hip_high >= -self.knee_low / 2)).all():
            raise ValueError("M20 sagittal workspace does not match this robot's joint ranges")

    def apply(self, term):
        heights = term._env.scene.sensors["v10_pgtt_scanner"].data.ray_hits_w[..., 2]
        flat = flat_scan(heights.index_select(1, self.corridor))[:, None]
        targets = term.processed_actions
        hip, knee = targets[:, self.hips], targets[:, self.knees]
        bounded_knee = knee.clamp(self.knee_low, self.knee_high)
        data = term._asset.data
        ceiling = outward_target_ceiling(data.joint_pos[:, self.hip_ids], data.joint_pos[:, self.knee_ids],
                                         data.joint_vel[:, self.hip_ids], data.joint_vel[:, self.knee_ids],
                                         self.direction)
        bounded_hip = limit_hip_target(hip.clamp(self.hip_low, self.hip_high), bounded_knee,
                                       self.direction, self.hip_low, self.hip_high, ceiling)
        course = getattr(term._env, "flat_course", None)
        if course is not None:
            # Expose the policy's sagittal targets in straight stress trials, inside the servo limits.
            stress = course.stress[:, None]
            bounded_hip = torch.where(stress, hip.clamp(self.hip_low, self.hip_high), bounded_hip)
            flat = flat | stress
        targets[:, self.hips] = torch.where(flat, bounded_hip, hip)
        targets[:, self.knees] = torch.where(flat, bounded_knee, knee)
        for columns, previous in ((self.hips, hip), (self.knees, knee)):
            final = targets[:, columns]
            normalized = (final - term._offset[:, columns]) / term._scale[:, columns]
            term.executed_actions[:, columns] = torch.where(
                final != previous, normalized, term.executed_actions[:, columns])


class FlatReachPositionAction(JointPositionAction):
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.executed_actions = torch.zeros_like(self.raw_actions)
        self.flat_reach = FlatReachLimiter(self)

    def process_actions(self, actions):
        super().process_actions(actions)
        self.executed_actions.copy_((self.processed_actions - self._offset) / self._scale)
        self.flat_reach.apply(self)

    def reset(self, env_ids=None):
        super().reset(env_ids)
        self.executed_actions[slice(None) if env_ids is None else env_ids] = 0


def executed_last_action(env):
    legs = env.action_manager.get_term("joint_pos")
    wheels = env.action_manager.get_term("joint_vel")
    return torch.cat((legs.executed_actions, getattr(wheels, "executed_actions", wheels.raw_actions)), dim=1)
