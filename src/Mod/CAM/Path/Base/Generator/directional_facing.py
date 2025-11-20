# -*- coding: utf-8 -*-
# SPDX-License-Identifier: LGPL-2.1-or-later
# ***************************************************************************
# *                                                                         *
# *   Copyright (c) 2025 sliptonic sliptonic@freecad.org                    *
# *                                                                         *
# *   This file is part of FreeCAD.                                         *
# *                                                                         *
# *   FreeCAD is free software: you can redistribute it and/or modify it    *
# *   under the terms of the GNU Lesser General Public License as           *
# *   published by the Free Software Foundation, either version 2.1 of the  *
# *   License, or (at your option) any later version.                       *
# *                                                                         *
# *   FreeCAD is distributed in the hope that it will be useful, but        *
# *   WITHOUT ANY WARRANTY; without even the implied warranty of            *
# *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU      *
# *   Lesser General Public License for more details.                       *
# *                                                                         *
# *   You should have received a copy of the GNU Lesser General Public      *
# *   License along with FreeCAD. If not, see                               *
# *   <https://www.gnu.org/licenses/>.                                      *
# *                                                                         *
# ***************************************************************************
"""
Directional (unidirectional) facing toolpath generator.

This module implements the unidirectional clearing pattern that cuts in the same
direction for every pass, providing consistent surface finish.

Feed moves (cutting) are aligned with the angle_degrees argument direction.

At the end of each cutting pass, the cutter retracts to safe height and moves laterally to
the start position of the next pass.

This strategy always maintains either climb or conventional milling direction.
"""

import FreeCAD
import Path
from . import facing_common

if False:
    Path.Log.setLevel(Path.Log.Level.DEBUG, Path.Log.thisModule())
    Path.Log.trackModule(Path.Log.thisModule())
else:
    Path.Log.setLevel(Path.Log.Level.INFO, Path.Log.thisModule())


def directional(
    polygon,
    tool_diameter,
    stepover_percent,
    pass_extension=None,
    retract_height=None,
    milling_direction="climb",
    reverse=False,
    angle_degrees=None,
):

    if pass_extension is None:
        pass_extension = tool_diameter * 0.5

    import math

    # 1) Establish frame from angle (default 0° = +X primary)
    theta = float(angle_degrees) if angle_degrees is not None else 0.0
    primary_vec, step_vec = facing_common.unit_vectors_from_angle(theta)
    primary_vec = FreeCAD.Vector(primary_vec).normalize()
    step_vec = FreeCAD.Vector(step_vec).normalize()

    origin = polygon.BoundBox.Center
    # 2) Compute projection bounds
    min_s, max_s = facing_common.project_bounds(polygon, primary_vec, origin)
    min_t, max_t = facing_common.project_bounds(polygon, step_vec, origin)

    if not (
        math.isfinite(min_s)
        and math.isfinite(max_s)
        and math.isfinite(min_t)
        and math.isfinite(max_t)
    ):
        Path.Log.error("Directional: non-finite projection bounds; aborting")
        return []

    # 3) Generate step positions along t – fixed to always fully clear (including at exactly 100%)
    r = tool_diameter / 2.0
    stepover_factor = max(stepover_percent / 100.0, 0.01)
    step_dist = tool_diameter * stepover_factor
    if step_dist > tool_diameter * 1.000001:
        step_dist = tool_diameter

    effective_width = max_t - min_t
    tol = tool_diameter / 10000.0

    step_positions = []
    if effective_width > tol:
        t = min_t + r
        while t <= max_t - r + tol:
            step_positions.append(t)
            t += step_dist

        # Always ensure the high side is covered – add extra pass if needed (this fixes the 100% stepover bug)
        if step_positions and step_positions[-1] + r < max_t - tol:
            step_positions.append(max_t - r)

    # If polygon is smaller than tool diameter → single centered pass
    if not step_positions:
        step_positions = [(min_t + max_t) / 2.0]

    # Reverse order only (do NOT mirror the values) → this fixes the inconsistency when reverse=True
    if reverse:
        step_positions = step_positions[::-1]

    Path.Log.debug(f"Directional: {len(step_positions)} passes generated (fixed version)")

    # 4) Slice and emit
    commands = []
    z = polygon.BoundBox.ZMin
    s_margin = pass_extension + tool_diameter
    kept_segments = 0

    for t in step_positions:
        intervals = facing_common.slice_wire_segments(polygon, primary_vec, step_vec, t, origin)
        if not intervals:
            continue

        for s0, s1 in intervals:
            tool_radius = tool_diameter / 2.0
            engagement_offset = facing_common.calculate_engagement_offset(
                tool_diameter, stepover_percent
            )
            total_extension = pass_extension + tool_radius + engagement_offset

            start_s = s0 - total_extension
            end_s = s1 + total_extension

            start_s = max(start_s, min_s - s_margin)
            end_s = min(end_s, max_s + s_margin)

            if end_s <= start_s:
                continue

            # Determine cutting direction (climb/conventional) – flip primary direction when reverse=True to maintain milling direction
            if milling_direction == "climb":
                if reverse:
                    p_start, p_end = start_s, end_s
                else:
                    p_start, p_end = end_s, start_s
            else:  # conventional
                if reverse:
                    p_start, p_end = end_s, start_s
                else:
                    p_start, p_end = start_s, end_s

            start_point = origin + primary_vec * p_start + step_vec * t
            end_point = origin + primary_vec * p_end + step_vec * t
            start_point.z = z
            end_point.z = z

            if commands:
                if retract_height is not None:
                    commands.append(Path.Command("G0", {"Z": retract_height}))
                    commands.append(Path.Command("G0", {"X": start_point.x, "Y": start_point.y}))
                    commands.append(Path.Command("G0", {"Z": z}))
                else:
                    commands.append(
                        Path.Command("G0", {"X": start_point.x, "Y": start_point.y, "Z": z})
                    )

            else:
                commands.append(
                    Path.Command("G0", {"X": start_point.x, "Y": start_point.y, "Z": z})
                )

            commands.append(Path.Command("G1", {"X": end_point.x, "Y": end_point.y, "Z": z}))
            kept_segments += 1

    Path.Log.debug(f"Directional: generated {kept_segments} segments")
    # Fallback: if nothing kept due to numeric guards, emit a single mid-line pass across bbox
    if kept_segments == 0:
        t_candidates = []
        # mid, min, max t positions
        t_candidates.append(0.5 * (min_t + max_t))
        t_candidates.append(min_t)
        t_candidates.append(max_t)
        for t in t_candidates:
            intervals = facing_common.slice_wire_segments(polygon, primary_vec, step_vec, t, origin)
            if not intervals:
                continue
            s0, s1 = intervals[0]
            start_s = max(s0 - pass_extension, min_s - s_margin)
            end_s = min(s1 + pass_extension, max_s + s_margin)
            if end_s <= start_s:
                continue
            if milling_direction == "climb":
                p_start, p_end = start_s, end_s
            else:
                p_start, p_end = end_s, start_s
            if reverse:
                p_start, p_end = p_end, p_start
            sp = (
                FreeCAD.Vector(origin)
                .add(FreeCAD.Vector(primary_vec).multiply(p_start))
                .add(FreeCAD.Vector(step_vec).multiply(t))
            )
            ep = (
                FreeCAD.Vector(origin)
                .add(FreeCAD.Vector(primary_vec).multiply(p_end))
                .add(FreeCAD.Vector(step_vec).multiply(t))
            )
            sp.z = z
            ep.z = z
            # Minimal preamble
            if retract_height is not None:
                commands.append(Path.Command("G0", {"Z": retract_height}))
                commands.append(Path.Command("G0", {"X": sp.x, "Y": sp.y}))
                commands.append(Path.Command("G0", {"Z": z}))
            else:
                commands.append(Path.Command("G1", {"X": sp.x, "Y": sp.y, "Z": z}))
            commands.append(Path.Command("G1", {"X": ep.x, "Y": ep.y, "Z": z}))
            break
    return commands
