from isaaclab.app import AppLauncher

# Launch Isaac Sim
app_launcher = AppLauncher()
simulation_app = app_launcher.app

import isaaclab.sim as sim_utils
from isaaclab.scene import InteractiveScene
from isaaclab.sim import SimulationContext

from isaaclab_tasks.manager_based.manipulation.humanoid.humanoid_scene_cfg import HumanoidSceneCfg

# Create simulation
sim_cfg = sim_utils.SimulationCfg(dt=0.005)
sim = SimulationContext(sim_cfg)

# Camera
sim.set_camera_view(
    eye=[3.0, 3.0, 2.0],
    target=[0.0, 0.0, 1.0],
)

# Create scene
scene_cfg = HumanoidSceneCfg(
    num_envs=10,
    env_spacing=1,
    clone_in_fabric=False,
)

scene = InteractiveScene(scene_cfg)

# Reset
sim.reset()

print("Robot spawned!")

# Main loop
while simulation_app.is_running():
    sim.step()

simulation_app.close()
