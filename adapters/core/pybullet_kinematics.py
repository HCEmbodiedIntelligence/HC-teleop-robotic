"""C++ Pinocchio forward kinematics, model synchronization, and waist IK (with mock-test compatibility)."""

from __future__ import annotations

from typing import Any

import numpy as np

from .arm_teleop_math import (
    orientation_error,
    quaternion_inverse,
    quaternion_multiply,
    quaternion_to_matrix,
)


def _get_bullet():
    import pybullet as bullet

    return bullet


def reset_model_joint_states(node: Any) -> None:
    """Synchronize selected scalar joints into the C++ Pinocchio model (or PyBullet mock)."""
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        if node.joint_state:
            kin.set_joint_positions_dict(node.joint_state)
        return

    selected = []
    for name, value in node.joint_state.items():
        index = node.joint_by_name.get(name)
        if index is not None and index in node.dof_by_joint:
            selected.append((index, value))
    if not selected:
        return
    bullet = _get_bullet()
    bulk = getattr(bullet, "resetJointStatesMultiDof", None)
    if callable(bulk) and getattr(node, "_model_sync_bulk_supported", True) is not False:
        try:
            bulk(
                node.robot_id,
                [index for index, _value in selected],
                [[value] for _index, value in selected],
                targetVelocities=[[0.0]] * len(selected),
                physicsClientId=node.physics_client,
            )
            return
        except (TypeError, NotImplementedError, bullet.error):
            node._model_sync_bulk_supported = False
    for index, value in selected:
        bullet.resetJointState(
            node.robot_id, index, value, physicsClientId=node.physics_client
        )


def reset_named_joints(
    node: Any,
    names: list[str] | tuple[str, ...] | Any,
    values_by_name: dict[str, float],
) -> None:
    """Reset a named set of joints to scalar values."""
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        for name in names:
            index = node.joint_by_name.get(name)
            if index is not None:
                kin.set_joint_by_index(int(index), float(values_by_name[name]))
        return

    bullet = _get_bullet()
    for name in names:
        index = node.joint_by_name.get(name)
        if index is not None:
            bullet.resetJointState(
                node.robot_id,
                index,
                float(values_by_name[name]),
                physicsClientId=node.physics_client,
            )


def set_group(node: Any, indices: list[int], values: np.ndarray) -> None:
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        kin.set_joints_by_indices(
            [int(i) for i in indices],
            [float(v) for v in values],
        )
        return

    bullet = _get_bullet()
    bulk = getattr(bullet, "resetJointStatesMultiDof", None)
    if (
        indices
        and callable(bulk)
        and getattr(node, "_model_sync_bulk_supported", True) is not False
    ):
        try:
            bulk(
                node.robot_id,
                list(indices),
                [[float(value)] for value in values],
                targetVelocities=[[0.0]] * len(indices),
                physicsClientId=node.physics_client,
            )
            return
        except (TypeError, NotImplementedError, bullet.error):
            node._model_sync_bulk_supported = False
    for index, value in zip(indices, values):
        bullet.resetJointState(
            node.robot_id,
            index,
            float(value),
            physicsClientId=node.physics_client,
        )


def root_pose(node: Any) -> tuple[np.ndarray, np.ndarray]:
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        position, orientation = kin.root_com_pose()
        return (
            np.array(position, dtype=float, copy=True),
            np.array(orientation, dtype=float, copy=True),
        )

    bullet = _get_bullet()
    position, orientation = bullet.getBasePositionAndOrientation(
        node.robot_id, physicsClientId=node.physics_client
    )
    return np.asarray(position, dtype=float), np.asarray(orientation, dtype=float)


def link_pose(node: Any, index: int) -> tuple[np.ndarray, np.ndarray]:
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        position, orientation = kin.link_pose(int(index))
        return (
            np.array(position, dtype=float, copy=True),
            np.array(orientation, dtype=float, copy=True),
        )

    bullet = _get_bullet()
    if index == -1:
        position, orientation = node._root_pose()
        dynamics = bullet.getDynamicsInfo(
            node.robot_id, -1, physicsClientId=node.physics_client
        )
        inv_pos, inv_ori = _invert_transform(dynamics[3], dynamics[4])
        return world_pose((np.asarray(position, dtype=float), np.asarray(orientation, dtype=float)), (inv_pos, inv_ori))
    state = bullet.getLinkState(
        node.robot_id,
        index,
        computeForwardKinematics=True,
        physicsClientId=node.physics_client,
    )
    return np.asarray(state[4], dtype=float), np.asarray(state[5], dtype=float)


def _invert_transform(
    position: Any, orientation: Any
) -> tuple[np.ndarray, np.ndarray]:
    inv_ori = quaternion_inverse(orientation)
    rot_inv = quaternion_to_matrix(inv_ori)
    inv_pos = -(rot_inv @ np.asarray(position, dtype=float))
    return np.asarray(inv_pos, dtype=float), np.asarray(inv_ori, dtype=float)


def relative_pose(
    parent: tuple[np.ndarray, np.ndarray],
    child: tuple[np.ndarray, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    inv_pos, inv_ori = _invert_transform(parent[0], parent[1])
    return world_pose((inv_pos, inv_ori), child)


def world_pose(
    parent: tuple[np.ndarray, np.ndarray],
    local: tuple[np.ndarray, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    rot_p = quaternion_to_matrix(parent[1])
    pos = np.asarray(parent[0], dtype=float) + rot_p @ np.asarray(local[0], dtype=float)
    ori = quaternion_multiply(parent[1], local[1])
    return np.asarray(pos, dtype=float), np.asarray(ori, dtype=float)


def all_dof_positions(node: Any) -> list[float]:
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        return [float(v) for v in kin.all_dof_positions()]

    bullet = _get_bullet()
    bulk_get = getattr(bullet, "getJointStates", None)
    if callable(bulk_get) and node.dof_joint_indices:
        try:
            states = bulk_get(
                node.robot_id,
                node.dof_joint_indices,
                physicsClientId=node.physics_client,
            )
            return [float(state[0]) for state in states]
        except (AttributeError, TypeError, NotImplementedError, bullet.error):
            pass
    return [
        float(
            bullet.getJointState(
                node.robot_id, index, physicsClientId=node.physics_client
            )[0]
        )
        for index in node.dof_joint_indices
    ]


def jacobian(
    node: Any,
    link_index: int,
    dof_positions: list[float] | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    kin = getattr(node, "_pinocchio_kinematics", None)
    if kin is not None:
        opt_pos = (
            [float(v) for v in dof_positions] if dof_positions is not None else None
        )
        lin, ang = kin.jacobian(int(link_index), opt_pos)
        return (
            np.array(lin, dtype=float, copy=True),
            np.array(ang, dtype=float, copy=True),
        )

    bullet = _get_bullet()
    positions = node._all_dof_positions() if dof_positions is None else dof_positions
    value = bullet.calculateJacobian(
        node.robot_id,
        link_index,
        [0.0, 0.0, 0.0],
        positions,
        node.zeros,
        node.zeros,
        physicsClientId=node.physics_client,
    )
    return np.asarray(value[0], dtype=float), np.asarray(value[1], dtype=float)


def _has_monkeypatched_kinematics_hooks(node: Any) -> bool:
    inst_dict = getattr(node, "__dict__", None)
    if not isinstance(inst_dict, dict):
        return False
    return any(
        hook in inst_dict
        for hook in (
            "_all_dof_positions",
            "_jacobian",
            "_link_pose",
            "_set_group",
            "_root_pose",
        )
    )


def solve_waist(
    node: Any,
    target_position: np.ndarray,
    target_orientation: np.ndarray,
    seed: np.ndarray,
) -> np.ndarray:
    body = node.body
    kin = getattr(node, "_pinocchio_kinematics", None)
    yaw_offset = getattr(body, "yaw_offset", None)
    pitch_offsets = [i for i in range(len(seed)) if i != yaw_offset]
    q_home = np.array(
        [node.initial_joints.get(body.joint_names[i], 0.0) for i in pitch_offsets],
        dtype=float,
    )
    ik_mode = str(
        node.body_config.get(
            "ik_mode",
            "2dof" if bool(node.body_config.get("unconstrained", False)) else "2dof",
        )
    )
    link_index = (
        body.target_link_index
        if body.target_link_index is not None
        else body.torso_index
    )

    if kin is not None and not _has_monkeypatched_kinematics_hooks(node):
        res = kin.solve_waist(
            [int(i) for i in body.joint_indices],
            int(yaw_offset) if yaw_offset is not None else None,
            np.asarray(body.lower, dtype=float),
            np.asarray(body.upper, dtype=float),
            q_home,
            np.asarray(node.body_config["pitch_axis_world"], dtype=float),
            float(node.body_config["ik_damping"]),
            float(node.body_config.get("ik_posture_gain", 0.5)),
            ik_mode,
            float(node.body_config.get("ik_forward_weight", 0.5)),
            int(node.body_config["ik_iterations"]),
            float(node.body_config["ik_max_update"]),
            int(link_index),
            np.asarray(target_position, dtype=float),
            np.asarray(target_orientation, dtype=float),
            np.asarray(seed, dtype=float),
        )
        body.forward_error = float(res.forward_error)
        body.lift_error = float(res.lift_error)
        body.pitch_error = float(res.pitch_error)
        return np.array(res.q, dtype=float, copy=True)

    q = np.clip(np.asarray(seed, dtype=float), body.lower, body.upper)
    pitch_dofs = [body.dof_indices[i] for i in pitch_offsets]
    lower = np.asarray(body.lower)[pitch_offsets]
    upper = np.asarray(body.upper)[pitch_offsets]
    pitch_axis = np.asarray(node.body_config["pitch_axis_world"], dtype=float)
    pitch_axis /= np.linalg.norm(pitch_axis)
    damping = float(node.body_config["ik_damping"])
    posture_gain = float(node.body_config.get("ik_posture_gain", 0.5))
    base_rotation = quaternion_to_matrix(node._root_pose()[1])
    fwd_axis = base_rotation[:, 0]
    up_axis = np.array([0.0, 0.0, 1.0])

    all_dofs_fn = getattr(node, "_all_dof_positions", None)
    dof_positions = list(all_dofs_fn()) if callable(all_dofs_fn) else None
    jac_accepts_positions = dof_positions is not None
    converged_state: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
    for _ in range(int(node.body_config["ik_iterations"])):
        node._set_group(body.joint_indices, q)
        position, orientation = node._link_pose(link_index)
        rotation_delta = orientation_error(target_orientation, orientation)
        if ik_mode == "3dof":
            fwd_error = float(fwd_axis @ (target_position - position))
            height_error = float(up_axis @ (target_position - position))
            pitch_error = float(pitch_axis @ rotation_delta)
            if (
                abs(fwd_error) < 0.002
                and abs(height_error) < 0.002
                and abs(pitch_error) < 0.002
            ):
                converged_state = (position, orientation, rotation_delta)
                break
        elif ik_mode == "2dof":
            height_error = float(target_position[2] - position[2])
            pitch_error = float(pitch_axis @ rotation_delta)
            if abs(height_error) < 0.002 and abs(pitch_error) < 0.002:
                converged_state = (position, orientation, rotation_delta)
                break
        else:
            error = np.r_[target_position - position, float(pitch_axis @ rotation_delta)]
            if np.linalg.norm(error) < 0.002:
                converged_state = (position, orientation, rotation_delta)
                break

        if jac_accepts_positions and dof_positions is not None:
            for dof_idx, q_val in zip(body.dof_indices, q):
                dof_positions[dof_idx] = float(q_val)
            try:
                linear, angular = node._jacobian(link_index, dof_positions=dof_positions)
            except TypeError:
                jac_accepts_positions = False
                linear, angular = node._jacobian(link_index)
        else:
            linear, angular = node._jacobian(link_index)
        linear_world = (base_rotation @ linear)[:, pitch_dofs]
        angular_world = (base_rotation @ angular)[:, pitch_dofs]

        if ik_mode == "3dof":
            fwd_weight = float(node.body_config.get("ik_forward_weight", 0.5))
            error = np.array(
                [fwd_error * fwd_weight, height_error, pitch_error], dtype=float
            )
            matrix = np.vstack(
                [
                    (fwd_axis @ linear_world).reshape(1, -1) * fwd_weight,
                    (up_axis @ linear_world).reshape(1, -1),
                    (pitch_axis @ angular_world).reshape(1, -1),
                ]
            )
            if posture_gain > 0.0:
                posture = q_home - q[pitch_offsets]
                reg = matrix.T @ matrix + (damping * damping + posture_gain) * np.eye(len(pitch_offsets))
                update = np.linalg.solve(reg, matrix.T @ error + posture_gain * posture)
            else:
                update = matrix.T @ np.linalg.solve(
                    matrix @ matrix.T + np.eye(3) * damping * damping, error
                )
        elif ik_mode == "2dof":
            error = np.array([height_error, pitch_error], dtype=float)
            matrix = np.vstack(
                [
                    linear_world[2:3, :],
                    (pitch_axis @ angular_world).reshape(1, -1),
                ]
            )
            reg = matrix @ matrix.T + np.eye(2) * damping * damping
            pseudo_inverse = matrix.T @ np.linalg.solve(reg, np.eye(2))
            update = pseudo_inverse @ error
            if posture_gain > 0.0:
                nullspace = np.eye(len(pitch_offsets)) - pseudo_inverse @ matrix
                posture = q_home - q[pitch_offsets]
                update += nullspace @ (posture * posture_gain)
        else:
            matrix = np.vstack(
                [
                    linear_world,
                    (pitch_axis @ angular_world).reshape(1, -1),
                ]
            )
            update = matrix.T @ np.linalg.solve(
                matrix @ matrix.T + np.eye(4) * damping * damping, error
            )
        norm = float(np.linalg.norm(update))
        max_update = float(node.body_config["ik_max_update"])
        if norm > max_update:
            update *= max_update / norm
        prev_pitch = q[pitch_offsets].copy()
        next_pitch = np.clip(prev_pitch + update, lower, upper)
        step_max = float(np.max(np.abs(next_pitch - prev_pitch))) if len(pitch_offsets) else 0.0
        q[pitch_offsets] = next_pitch
        if step_max < 1e-6:
            if step_max == 0.0:
                converged_state = (position, orientation, rotation_delta)
            break
    if converged_state is not None:
        position, orientation, final_rot_delta = converged_state
    else:
        node._set_group(body.joint_indices, q)
        position, orientation = node._link_pose(link_index)
        final_rot_delta = orientation_error(target_orientation, orientation)
    body.forward_error = abs(float(fwd_axis @ (target_position - position)))
    body.lift_error = abs(float(target_position[2] - position[2]))
    body.pitch_error = abs(float(pitch_axis @ final_rot_delta))
    return q
