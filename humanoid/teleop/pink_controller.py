import numpy as np
import pinocchio as pin
from pink import Configuration, solve_ik
from pink.tasks import FrameTask, PostureTask


class HumanoidPinkController:
    """
    Pink IK controller for the G1 humanoid.
    """

    def __init__(self, urdf_path, mesh_dirs=None, left_ee="left_rubber_hand", right_ee="right_rubber_hand", dt=0.01):
        if mesh_dirs is None:
            mesh_dirs = []

        self.dt = dt

        self.robot = pin.RobotWrapper.BuildFromURDF(
            urdf_path,
            package_dirs=mesh_dirs,
        )

        self.model = self.robot.model
        self.data = self.robot.data

        self.q = pin.neutral(self.model)

        self.configuration = Configuration(
            self.model,
            self.data,
            self.q,
        )

        self.left_task = FrameTask(
            left_ee,
            position_cost=1.0,
            orientation_cost=0.5,
        )

        self.right_task = FrameTask(
            right_ee,
            position_cost=1.0,
            orientation_cost=0.5,
        )

        self.posture_task = PostureTask(cost=1e-3)
        self.posture_task.set_target(self.q)

        self.tasks = [
            self.left_task,
            self.right_task,
            self.posture_task,
        ]

    def reset(self):
        self.q = pin.neutral(self.model)
        self.configuration = Configuration(
            self.model,
            self.data,
            self.q,
        )
        self.posture_task.set_target(self.q)

    def sync_from_isaac(self, joint_positions, joint_names):
        q = self.q.copy()

        for name, value in zip(joint_names, joint_positions):
            jid = self.model.getJointId(name)
            if jid == 0:
                continue
            q[self.model.joints[jid].idx_q] = value

        self.q = q
        self.configuration = Configuration(
            self.model,
            self.data,
            self.q,
        )

    def set_targets(self, left_pos, left_quat_xyzw, right_pos, right_quat_xyzw):
        lquat = pin.Quaternion(
            left_quat_xyzw[3],
            left_quat_xyzw[0],
            left_quat_xyzw[1],
            left_quat_xyzw[2],
        )

        rquat = pin.Quaternion(
            right_quat_xyzw[3],
            right_quat_xyzw[0],
            right_quat_xyzw[1],
            right_quat_xyzw[2],
        )

        self.left_task.set_target(pin.SE3(lquat.matrix(), np.asarray(left_pos)))

        self.right_task.set_target(pin.SE3(rquat.matrix(), np.asarray(right_pos)))

    def solve(self):
        dq = solve_ik(
            self.configuration,
            self.tasks,
            dt=self.dt,
            solver="quadprog",
        )

        self.configuration.integrate_inplace(
            dq,
            self.dt,
        )

        self.q = self.configuration.q.copy()

    def get_joint_targets(self, joint_names):
        cmd = []

        for name in joint_names:
            jid = self.model.getJointId(name)
            cmd.append(self.q[self.model.joints[jid].idx_q])

        return np.asarray(cmd)

    def step(self, joint_positions, joint_names, left_pos, left_quat, right_pos, right_quat):
        self.sync_from_isaac(
            joint_positions,
            joint_names,
        )

        self.set_targets(
            left_pos,
            left_quat,
            right_pos,
            right_quat,
        )

        self.solve()

        return self.get_joint_targets(joint_names)
