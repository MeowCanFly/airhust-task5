#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Project image pixels onto the ground plane using the calibrated camera pose."""

import math

import numpy as np


# Gazebo cameras look along local +x. ROS optical frames use z forward,
# x right and y down.
OPTICAL_TO_CAMERA = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
])


def quaternion_to_matrix(quaternion):
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("pose orientation is a zero quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def pixel_to_ground(pixel, camera_matrix, camera_position, camera_rotation, ground_z):
    fx = camera_matrix[0, 0]
    fy = camera_matrix[1, 1]
    if fx <= 0 or fy <= 0:
        raise ValueError("camera focal lengths must be positive")

    optical_ray = np.array([
        (pixel[0] - camera_matrix[0, 2]) / fx,
        (pixel[1] - camera_matrix[1, 2]) / fy,
        1.0,
    ])
    map_ray = camera_rotation @ (OPTICAL_TO_CAMERA @ optical_ray)
    if map_ray[2] >= -1e-9:
        return None

    distance = (ground_z - camera_position[2]) / map_ray[2]
    if distance <= 0:
        return None
    return camera_position + distance * map_ray


def pixel_to_map(
    pixel,
    camera_matrix,
    drone_position,
    drone_quaternion,
    camera_translation,
    camera_rpy,
    ground_z=0.0,
):
    camera_matrix = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
    drone_position = np.asarray(drone_position, dtype=float)
    camera_translation = np.asarray(camera_translation, dtype=float)
    map_from_base = quaternion_to_matrix(drone_quaternion)
    base_from_camera = rpy_to_matrix(camera_rpy)

    camera_position = drone_position + map_from_base @ camera_translation
    map_from_camera = map_from_base @ base_from_camera
    return pixel_to_ground(
        pixel,
        camera_matrix,
        camera_position,
        map_from_camera,
        ground_z,
    )
