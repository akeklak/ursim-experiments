from __future__ import annotations

from dataclasses import dataclass
import math

import mujoco
import numpy as np


BOX_START = (0.85, 0.2, 0.08)
BOX_HALF_SIZE = (0.09, 0.09, 0.08)
J6_COLLIDER_RADIUS = 0.05
J6_COLLIDER_HALF_LENGTH = 0.07
CONTACT_TIME_CONSTANT = 0.025
CONTACT_DAMPING_RATIO = 1.5
WRENCH_FILTER_TIME_CONSTANT = 0.006

# Dedicated contact categories keep the arm out of the floor without letting
# the end-link collider disturb the box while a test is being staged.
GROUND_CATEGORY = 1
BOX_CATEGORY = 4
J6_CATEGORY = 8


@dataclass(slots=True)
class PhysicsState:
    tracking_error: float
    box_position: list[float]
    box_quaternion: list[float]
    tcp_position: list[float]
    wrench_world: list[float]
    contact_force: float
    robot_ground_force: float


class UR20Twin:
    """UR20 kinematics plus a MuJoCo floor/box contact experiment."""

    def __init__(self) -> None:
        from robot_descriptions import ur20_description
        from robot_descriptions._xacro import get_urdf_path

        urdf_path = get_urdf_path(ur20_description)
        with open(urdf_path, encoding="utf-8") as urdf_file:
            urdf = urdf_file.read().replace("file://", "")

        spec = mujoco.MjSpec.from_string(urdf)
        spec.option.timestep = 0.002
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.iterations = 80
        spec.option.noslip_iterations = 4

        # J6 is the one robot contact body in this experiment. The official
        # meshes still provide the kinematic chain, but do not collide.
        for geom in spec.geoms:
            geom.contype = 0
            geom.conaffinity = 0

        ground = spec.worldbody.add_geom()
        ground.name = "experiment_ground"
        ground.type = mujoco.mjtGeom.mjGEOM_PLANE
        ground.size = [3.0, 3.0, 0.1]
        ground.rgba = [0.82, 0.82, 0.79, 1.0]
        ground.contype = GROUND_CATEGORY
        ground.conaffinity = BOX_CATEGORY | J6_CATEGORY
        ground.friction = [0.9, 0.005, 0.0001]

        box_body = spec.worldbody.add_body()
        box_body.name = "experiment_box"
        box_body.pos = list(BOX_START)
        box_joint = box_body.add_freejoint()
        box_joint.name = "experiment_box_free"
        box = box_body.add_geom()
        box.name = "experiment_box_geom"
        box.type = mujoco.mjtGeom.mjGEOM_BOX
        box.size = list(BOX_HALF_SIZE)
        box.rgba = [0.91, 0.43, 0.12, 1.0]
        box.mass = 2.0
        box.contype = BOX_CATEGORY
        box.conaffinity = GROUND_CATEGORY | J6_CATEGORY
        box.friction = [0.65, 0.01, 0.001]
        # The proxy is infinitely stiff kinematically, so a three-timestep
        # contact (the old 6 ms setting) produced visible contact chatter.
        # A critically damped-ish 25 ms contact still feels firm at 500 Hz,
        # but gives the external UR force loop enough phase margin to settle.
        box.solref = [CONTACT_TIME_CONSTANT, CONTACT_DAMPING_RATIO]

        # This fitted cylinder follows the final J6 link. Its flat face ends at
        # the flange origin and its body extends 140 mm back along tool Z,
        # matching the cylindrical last section of the UR20.
        tcp_body = spec.worldbody.add_body()
        tcp_body.name = "tcp_contact_proxy"
        tcp_body.mocap = True
        tcp_body.pos = [0.0, 0.0, 2.0]
        tcp_geom = tcp_body.add_geom()
        tcp_geom.name = "tcp_contact_geom"
        tcp_geom.type = mujoco.mjtGeom.mjGEOM_CYLINDER
        tcp_geom.pos = [0.0, 0.0, -J6_COLLIDER_HALF_LENGTH]
        tcp_geom.size = [J6_COLLIDER_RADIUS, J6_COLLIDER_HALF_LENGTH, 0.0]
        tcp_geom.rgba = [0.08, 0.67, 0.82, 0.38]
        tcp_geom.contype = J6_CATEGORY
        tcp_geom.conaffinity = GROUND_CATEGORY | BOX_CATEGORY
        tcp_geom.friction = [0.8, 0.01, 0.001]
        tcp_geom.solref = [CONTACT_TIME_CONSTANT, CONTACT_DAMPING_RATIO]

        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._joint_ids = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in (
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            )
        ]
        self._qpos_addresses = [int(self.model.jnt_qposadr[joint_id]) for joint_id in self._joint_ids]
        self._dof_addresses = [int(self.model.jnt_dofadr[joint_id]) for joint_id in self._joint_ids]
        # MuJoCo folds URDF fixed bodies (flange/tool0) into wrist_3_link at
        # compile time. Their origins coincide for this contact proxy.
        self._tool_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "wrist_3_link"
        )
        self._tcp_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "tcp_contact_proxy"
        )
        self._tcp_mocap_id = int(self.model.body_mocapid[self._tcp_body_id])
        self._tcp_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "tcp_contact_geom"
        )
        self._ground_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "experiment_ground"
        )
        self._box_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "experiment_box_geom"
        )
        box_joint_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "experiment_box_free"
        )
        self._box_qpos_address = int(self.model.jnt_qposadr[box_joint_id])
        self._box_dof_address = int(self.model.jnt_dofadr[box_joint_id])
        self._filtered_wrench = np.zeros(6, dtype=float)
        self._tcp_jacobian = np.zeros((6, 6), dtype=float)
        self.reset_box()
        self.sync([0.0] * 6)

    def reset_box(self) -> None:
        address = self._box_qpos_address
        self.data.qpos[address : address + 3] = BOX_START
        self.data.qpos[address + 3 : address + 7] = [1.0, 0.0, 0.0, 0.0]
        dof = self._box_dof_address
        self.data.qvel[dof : dof + 6] = 0.0
        self._filtered_wrench[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def sync(self, actual_q: list[float]) -> PhysicsState:
        q = np.asarray(actual_q[:6], dtype=float)
        for index, address in enumerate(self._qpos_addresses):
            self.data.qpos[address] = q[index]
        for address in self._dof_addresses:
            self.data.qvel[address] = 0.0

        # Resolve the real flange pose, then move the idealized pusher there
        # before advancing the box dynamics by one 2 ms step.
        mujoco.mj_kinematics(self.model, self.data)
        tcp_position = self.data.xpos[self._tool_body_id].copy()
        self.data.mocap_pos[self._tcp_mocap_id] = tcp_position
        rotation = self.data.xmat[self._tool_body_id].reshape(3, 3)
        tcp_quaternion = np.zeros(4, dtype=float)
        mujoco.mju_mat2Quat(tcp_quaternion, rotation.reshape(-1))
        self.data.mocap_quat[self._tcp_mocap_id] = tcp_quaternion
        jacobian_position = np.zeros((3, self.model.nv), dtype=float)
        jacobian_rotation = np.zeros((3, self.model.nv), dtype=float)
        mujoco.mj_jacBody(
            self.model,
            self.data,
            jacobian_position,
            jacobian_rotation,
            self._tool_body_id,
        )
        robot_dofs = np.asarray(self._dof_addresses, dtype=int)
        self._tcp_jacobian = np.vstack((jacobian_position, jacobian_rotation))[:, robot_dofs]
        mujoco.mj_step(self.model, self.data)

        force_world = np.zeros(3, dtype=float)
        torque_world = np.zeros(3, dtype=float)
        robot_ground_force = 0.0
        for contact_index in range(self.data.ncon):
            contact = self.data.contact[contact_index]
            if self._ground_geom_id in (contact.geom1, contact.geom2):
                other_geom = contact.geom2 if contact.geom1 == self._ground_geom_id else contact.geom1
                if other_geom == self._tcp_geom_id:
                    ground_wrench = np.zeros(6, dtype=float)
                    mujoco.mj_contactForce(self.model, self.data, contact_index, ground_wrench)
                    robot_ground_force += abs(float(ground_wrench[0]))
            if self._tcp_geom_id not in (contact.geom1, contact.geom2):
                continue
            local_wrench = np.zeros(6, dtype=float)
            mujoco.mj_contactForce(self.model, self.data, contact_index, local_wrench)
            normal = np.asarray(contact.frame, dtype=float).reshape(3, 3)[0]
            direction = -normal if contact.geom1 == self._tcp_geom_id else normal
            contact_force = direction * abs(local_wrench[0])
            force_world += contact_force
            torque_world += np.cross(np.asarray(contact.pos) - tcp_position, contact_force)

        raw_wrench = np.concatenate((force_world, torque_world))
        force_norm = np.linalg.norm(raw_wrench[:3])
        if force_norm > 400.0:
            raw_wrench[:3] *= 400.0 / force_norm
        torque_norm = np.linalg.norm(raw_wrench[3:])
        if torque_norm > 40.0:
            raw_wrench[3:] *= 40.0 / torque_norm
        filter_alpha = 1.0 - math.exp(-self.model.opt.timestep / WRENCH_FILTER_TIME_CONSTANT)
        self._filtered_wrench += filter_alpha * (raw_wrench - self._filtered_wrench)

        address = self._box_qpos_address
        box_position = self.data.qpos[address : address + 3].copy()
        box_quaternion = self.data.qpos[address + 3 : address + 7].copy()
        return PhysicsState(
            tracking_error=0.0,
            box_position=box_position.tolist(),
            box_quaternion=box_quaternion.tolist(),
            tcp_position=tcp_position.tolist(),
            wrench_world=self._filtered_wrench.tolist(),
            contact_force=float(np.linalg.norm(self._filtered_wrench[:3])),
            robot_ground_force=min(robot_ground_force, 1000.0),
        )

    def joint_torques_for_wrench(self, wrench_world: list[float]) -> np.ndarray:
        """Map a world-frame TCP wrench into the six UR20 joints."""
        wrench = np.asarray(wrench_world, dtype=float)
        if wrench.shape != (6,):
            raise ValueError("TCP wrench must contain six values")
        return self._tcp_jacobian.T @ wrench

    def tcp_velocity(self, joint_velocity: list[float]) -> np.ndarray:
        """Return world-frame TCP linear/angular velocity from joint velocity."""
        velocity = np.asarray(joint_velocity, dtype=float)
        if velocity.shape != (6,):
            raise ValueError("joint velocity must contain six values")
        return self._tcp_jacobian @ velocity
