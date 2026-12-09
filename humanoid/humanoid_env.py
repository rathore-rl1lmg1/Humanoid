from isaaclab.envs import ManagerBasedEnv

from .humanoid_env_cfg import HumanoidEnvCfg


class HumanoidEnv(ManagerBasedEnv):
    cfg: HumanoidEnvCfg

    def __init__(self, cfg, **kwargs):
        super().__init__(cfg, **kwargs)
