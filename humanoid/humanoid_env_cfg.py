import isaaclab.sim as sim_utils
from isaaclab.envs import ManagerBasedEnvCfg
from isaaclab.utils import configclass

from isaaclab_tasks.manager_based.manipulation.humanoid.humanoid_scene_cfg import (
    HumanoidSceneCfg,
)


@configclass
class HumanoidEnvCfg(ManagerBasedEnvCfg):
    scene = HumanoidSceneCfg(
        num_envs=10,
        env_spacing=2.0,
        clone_in_fabric=False,
    )

    sim = sim_utils.SimulationCfg(
        dt=0.005,
        render_interval=4,
    )

    # This is a spawn-only environment: no MDP is defined, so the action and
    # observation managers are configured with no terms.
    decimation = 1
    actions = {}
    observations = {}
