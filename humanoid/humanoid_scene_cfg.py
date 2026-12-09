import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils import configclass

from .humanoid_cfg import HUMANOID_CFG


@configclass
class HumanoidSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(
        prim_path="/World/defaultGroundPlane",
        spawn=sim_utils.GroundPlaneCfg(),
    )

    light = AssetBaseCfg(
        prim_path="/World/Light",
        spawn=sim_utils.DomeLightCfg(
            intensity=5000.0,
            color=(1.0, 1.0, 1.0),
        ),
    )

    robot = HUMANOID_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Robot",
    )
