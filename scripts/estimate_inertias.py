#!/usr/bin/env python3
"""Estimate link inertias from the visual geometry; see README for assumptions."""

import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
DENSITY = 7850.0
THICKNESS = 0.003175
MECHANISM_FACTOR = 1.2
TARGET_MASS = 25.0 * 0.45359237
MOTOR_MASS = 42.0 * 0.028349523125
MOTOR_RADIUS = 2.125 * 0.0254 / 2
MOTOR_LENGTH = 5.447 * 0.0254
MOTORS = {'second_link': 4, 'third_link': 2}


def rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def transform(point, matrix, offset):
    return tuple(sum(matrix[i][j] * point[j] for j in range(3)) + offset[i]
                 for i in range(3))


def mesh_shell(path, scale, matrix, offset):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f'{path} is not a binary STL')

    area = 0.0
    first = [0.0] * 3
    second = [[0.0] * 3 for _ in range(3)]
    for row in struct.iter_unpack('<12fH', data[84:]):
        vertices = [
            transform(tuple(row[k + i] * scale[i] for i in range(3)), matrix, offset)
            for k in (3, 6, 9)
        ]
        u = [vertices[1][i] - vertices[0][i] for i in range(3)]
        v = [vertices[2][i] - vertices[0][i] for i in range(3)]
        cross = (u[1] * v[2] - u[2] * v[1],
                 u[2] * v[0] - u[0] * v[2],
                 u[0] * v[1] - u[1] * v[0])
        a = math.sqrt(sum(x * x for x in cross)) / 2.0
        sums = [sum(vertex[i] for vertex in vertices) for i in range(3)]
        area += a
        for i in range(3):
            first[i] += a * sums[i] / 3.0
            for j in range(3):
                second[i][j] += a * (
                    sums[i] * sums[j] +
                    sum(vertex[i] * vertex[j] for vertex in vertices)
                ) / 12.0

    center = tuple(value / area for value in first)
    mass = area * THICKNESS * DENSITY
    covariance = [[second[i][j] / area - center[i] * center[j]
                   for j in range(3)] for i in range(3)]
    inertia = [[mass * (sum(covariance[k][k] for k in range(3)) *
                        (i == j) - covariance[i][j])
                for j in range(3)] for i in range(3)]
    return mass, center, inertia


def box_inertia(mass, size):
    return [mass * (size[(i + 1) % 3] ** 2 + size[(i + 2) % 3] ** 2) / 12.0
            for i in range(3)]


def primitive_shell(shape):
    if shape.tag == 'box':
        outer = tuple(float(x) for x in shape.get('size').split())
        inner = tuple(x - 2 * THICKNESS for x in outer)
        outer_mass = DENSITY * math.prod(outer)
        inner_mass = DENSITY * math.prod(inner)
        outside = box_inertia(outer_mass, outer)
        inside = box_inertia(inner_mass, inner)
    elif shape.tag == 'cylinder':
        radius, length = float(shape.get('radius')), float(shape.get('length'))
        inner_radius, inner_length = radius - THICKNESS, length - 2 * THICKNESS
        outer_mass = DENSITY * math.pi * radius ** 2 * length
        inner_mass = DENSITY * math.pi * inner_radius ** 2 * inner_length

        def cylinder_inertia(mass, r, h):
            return (mass * (3 * r * r + h * h) / 12,
                    mass * (3 * r * r + h * h) / 12,
                    mass * r * r / 2)

        outside = cylinder_inertia(outer_mass, radius, length)
        inside = cylinder_inertia(inner_mass, inner_radius, inner_length)
    else:
        raise ValueError(f'Unsupported geometry: {shape.tag}')
    return outer_mass - inner_mass, [a - b for a, b in zip(outside, inside)]


def structure(link):
    visual = link.find('visual')
    shape = visual.find('geometry')[0]
    origin = visual.find('origin')
    xyz = tuple(float(x) for x in origin.get('xyz', '0 0 0').split())
    rpy = tuple(float(x) for x in origin.get('rpy', '0 0 0').split())
    matrix = rotation(rpy)
    if shape.tag == 'mesh':
        filename = shape.get('filename').removeprefix('package://zebra_zero/')
        scale = tuple(float(x) for x in shape.get('scale', '1 1 1').split())
        mass, center, inertia = mesh_shell(ROOT / filename, scale, matrix, xyz)
    else:
        mass, diagonal = primitive_shell(shape)
        center = xyz
        inertia = [[sum(matrix[i][k] * diagonal[k] * matrix[j][k]
                        for k in range(3)) for j in range(3)] for i in range(3)]

    factor = 1.0 if link.get('name') == 'base_link' else MECHANISM_FACTOR
    mass *= factor
    inertia = [[value * factor for value in row] for row in inertia]
    return mass, center, inertia


def structure_scale(links):
    remaining = TARGET_MASS - sum(MOTORS.values()) * MOTOR_MASS
    if remaining <= 0:
        raise ValueError('Motor mass must be less than the measured total mass')
    return remaining / sum(structure(link)[0] for link in links)


def estimate(link, scale):
    mass, center, inertia = structure(link)
    mass *= scale
    inertia = [[value * scale for value in row] for row in inertia]
    motor_mass = MOTORS.get(link.get('name'), 0) * MOTOR_MASS
    transverse = motor_mass * (3 * MOTOR_RADIUS ** 2 + MOTOR_LENGTH ** 2) / 12
    inertia[0][0] += transverse
    inertia[1][1] += transverse
    inertia[2][2] += motor_mass * MOTOR_RADIUS ** 2 / 2
    return mass + motor_mass, center, inertia


def main():
    robot = ET.parse(ROOT / 'urdf' / 'arm.urdf.xacro').getroot()
    links = [link for link in robot.findall('link') if link.find('inertial') is not None]
    scale = structure_scale(links)
    print(f'Non-motor mass scale: {scale:.8f}')
    for link in links:
        mass, center, inertia = estimate(link, scale)
        print(f'{link.get("name")}: mass={mass:.8f} '
              f'xyz="{" ".join(f"{value:.8f}" for value in center)}"')
        print('  ' + ' '.join(f'i{"xyz"[i]}{"xyz"[j]}="{inertia[i][j]:.8f}"'
                             for i, j in ((0, 0), (0, 1), (0, 2),
                                          (1, 1), (1, 2), (2, 2))))


if __name__ == '__main__':
    main()
