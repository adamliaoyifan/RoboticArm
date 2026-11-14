#!/usr/bin/env python3
"""Reachability atlas: pre-computed (x,y,z,yaw) reachability grid.

Pure-Python module (no ROS). Loads a .npz data file + .yaml metadata,
provides O(1) lookup for placement candidate filtering, and stores IK
seed joint states for fast convergence.

Grid is defined in ``container_link`` coordinates (exterior bottom-face
origin): X/Y follow the semantic inner bounds and Z is sampled between the
configured slab-top floor and ceiling.
"""

from __future__ import division

import math
import os
from collections import namedtuple

import numpy as np
import yaml


UNKNOWN = 0
UNREACHABLE = 1
MARGINAL = 2
REACHABLE = 3

STATUS_NAMES = {
    UNKNOWN: "unknown",
    UNREACHABLE: "unreachable",
    MARGINAL: "marginal",
    REACHABLE: "reachable",
}

QueryResult = namedtuple(
    "QueryResult",
    (
        "status",
        "opening_connected",
        "contact_seeds",
        "transit_seeds",
        "solution_count",
        "joint_margin",
        "manipulability",
        "neighbor_confidence",
        "hard_reject_safe",
        "score",
        "reason",
        "indices",
        "yaw_error",
    ),
)


class ReachabilityAtlas:
    """Pre-computed reachability grid for placement candidate filtering."""

    UNKNOWN = UNKNOWN
    UNREACHABLE = UNREACHABLE
    MARGINAL = MARGINAL
    REACHABLE = REACHABLE

    def __init__(self, data, meta):
        """Initialize from loaded data dict and metadata dict.

        Args:
            data: v2 arrays, or legacy v1 arrays (reachable and seed_joints).
            meta: dict with grid definition and metadata.
        """
        self._meta = dict(meta)
        # ST06/F14: a v2+ artifact carries the directed-concrete-tool
        # contract block (validated by frame_contracts.validate_atlas at
        # build time). Its presence switches the query layer to DIRECTED
        # 2pi semantics; v1/v2 artifacts keep the pi-folded behavior.
        contract = meta.get("contract")
        self._contract = dict(contract) if isinstance(contract, dict) else None
        grid = meta["grid"]
        self._resolution = float(grid["resolution_xyz"])
        self._origin = [float(v) for v in grid["origin"]]
        self._size = list(grid["size"])  # [nx, ny, nz]
        self._yaw_bins = [float(y) for y in grid["yaw_bins"]]
        self._transit_clearance = float(grid.get("transit_clearance", 0.30))
        self._nx, self._ny, self._nz = self._size
        self._nyaw = len(self._yaw_bins)
        self._shape = (self._nx, self._ny, self._nz, self._nyaw)

        query_meta = meta.get("query", {})
        self._yaw_tolerance = float(
            query_meta.get("yaw_tolerance", grid.get("yaw_tolerance", 0.10)))
        self._hard_reject_min_confidence = float(
            query_meta.get(
                "hard_reject_min_neighbor_confidence",
                meta.get("hard_reject_min_neighbor_confidence", 0.90)))
        self._interior_fraction = float(
            query_meta.get("hard_reject_interior_fraction", 0.10))

        self._load_arrays(data)

    def _grid_array(self, value, name, dtype, default):
        if value is None:
            return np.full(self._shape, default, dtype=dtype)
        array = np.asarray(value, dtype=dtype)
        if array.shape != self._shape:
            raise ValueError("%s has shape %r, expected %r" % (
                name, array.shape, self._shape))
        return array

    def _seed_array(self, value, name):
        if value is None:
            return np.zeros(self._shape + (0, 6), dtype=np.float64)
        array = np.asarray(value, dtype=np.float64)
        if array.shape == self._shape + (6,):
            array = np.expand_dims(array, axis=-2)
        if array.ndim != 6 or array.shape[:4] != self._shape or array.shape[-1] != 6:
            raise ValueError(
                "%s must have shape %r + (nseed, 6), got %r" % (
                    name, self._shape, array.shape))
        return array

    @staticmethod
    def _pad_seeds(array, nseed):
        if array.shape[-2] == nseed:
            return array
        padded = np.zeros(array.shape[:4] + (nseed, 6), dtype=np.float64)
        padded[..., :array.shape[-2], :] = array
        return padded

    def _load_arrays(self, data):
        """Normalize both on-disk schemas to the v2 in-memory schema."""
        legacy = "status" not in data
        reachable = self._grid_array(
            data.get("reachable"), "reachable", np.bool_, False)

        if legacy:
            status = np.where(reachable, REACHABLE, UNREACHABLE).astype(np.uint8)
            margin = data.get("joint_margin")
            marginal_threshold = float(
                self._meta.get("marginal_joint_margin", 0.10))
            if margin is not None:
                margin_array = self._grid_array(
                    margin, "joint_margin", np.float32, np.nan)
                status[np.logical_and(
                    reachable, margin_array < marginal_threshold)] = MARGINAL
            legacy_seeds = data.get("seed_joints")
            contact_seeds = self._seed_array(legacy_seeds, "seed_joints")
            transit_seeds = self._seed_array(legacy_seeds, "seed_joints")
        else:
            status = self._grid_array(
                data.get("status"), "status", np.uint8, UNKNOWN)
            if np.any(status > REACHABLE):
                raise ValueError("status contains values outside schema v2")
            contact_seeds = self._seed_array(
                data.get("contact_seeds", data.get("seed_joints")),
                "contact_seeds")
            transit_seeds = self._seed_array(
                data.get("transit_seeds", data.get("seed_joints")),
                "transit_seeds")

        self._contact_seed_capacity = contact_seeds.shape[-2]
        self._transit_seed_capacity = transit_seeds.shape[-2]
        nseed = max(self._contact_seed_capacity, self._transit_seed_capacity)
        self._contact_seeds = self._pad_seeds(contact_seeds, nseed)
        self._transit_seeds = self._pad_seeds(transit_seeds, nseed)
        self._nseed = nseed

        self._status = status.astype(np.uint8, copy=False)
        self._reachable = np.logical_or(
            self._status == MARGINAL, self._status == REACHABLE)
        self._contact_ik = self._grid_array(
            data.get("contact_ik"), "contact_ik", np.bool_, False)
        self._transit_ik = self._grid_array(
            data.get("transit_ik"), "transit_ik", np.bool_, False)
        self._opening_connected = self._grid_array(
            data.get("opening_connected"), "opening_connected", np.bool_, False)
        self._solution_count = self._grid_array(
            data.get("solution_count"), "solution_count", np.uint8, 0)
        if legacy and "solution_count" not in data:
            self._solution_count[self._reachable] = 1
        self._joint_margin = self._grid_array(
            data.get("joint_margin"), "joint_margin", np.float32, np.nan)
        self._manipulability = self._grid_array(
            data.get("manipulability"), "manipulability", np.float32, np.nan)
        self._neighbor_confidence = self._grid_array(
            data.get("neighbor_confidence"),
            "neighbor_confidence", np.float32, 0.0)
        # v3 sampling record. Absent on older atlases; omitted from save then.
        self._lift_clearance = None
        self._branch_kind = None
        if "lift_clearance" in data:
            self._lift_clearance = self._grid_array(
                data.get("lift_clearance"), "lift_clearance", np.float32, np.nan)
        if "branch_kind" in data:
            self._branch_kind = self._grid_array(
                data.get("branch_kind"), "branch_kind", np.uint8, 0)
        # ST06 per-branch transit provenance: the lift each vertical
        # transit seed was solved at, and the exact container-frame target
        # of EVERY transit seed (internal branches carry their predecessor
        # carry target). v3 artifacts must round-trip both; the FK
        # certifier fails closed when a seeded row lacks a target.
        self._transit_lift = None
        self._transit_target = None
        if "transit_lift" in data:
            lift = np.asarray(data["transit_lift"], dtype=np.float32)
            if lift.shape != self._shape + (self._nseed,):
                raise ValueError(
                    "transit_lift must have shape %r + (nseed,), got %r" % (
                        self._shape, lift.shape))
            self._transit_lift = lift
        if "transit_target" in data:
            target = np.asarray(data["transit_target"], dtype=np.float32)
            if target.shape != self._shape + (self._nseed, 3):
                raise ValueError(
                    "transit_target must have shape %r + (nseed, 3), got %r"
                    % (self._shape, target.shape))
            self._transit_target = target

        # Optional per-seed hints. Old artifacts retain storage order; quality
        # never supplies collision or complete-edge evidence.
        self._branch_quality = {}
        for name in ('branch_joint_margin', 'branch_joint_travel', 'branch_kind_by_seed'):
            if name in data:
                values = np.asarray(data[name])
                if values.shape != self._shape + (self._nseed,):
                    raise ValueError('invalid per-branch quality shape: '+name)
                self._branch_quality[name] = values

        # Kept for callers that used the v1 private member.
        self._seeds = (
            self._contact_seeds[..., 0, :]
            if self._nseed else np.zeros(self._shape + (6,), dtype=np.float64))

    # ── Loading / Saving ─────────────────────────────────────────────

    @classmethod
    def load(cls, npz_path, meta_path):
        """Load atlas from .npz + .yaml files."""
        data = dict(np.load(npz_path, allow_pickle=False))
        with open(meta_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)
        return cls(data, meta)

    def save(self, npz_path, meta_path):
        """Save schema v2 plus v1 compatibility arrays."""
        os.makedirs(os.path.dirname(npz_path) or ".", exist_ok=True)
        payload = dict(
            status=self._status,
            opening_connected=self._opening_connected,
            reachable=self._reachable,
            contact_ik=self._contact_ik,
            transit_ik=self._transit_ik,
            contact_seeds=self._contact_seeds,
            transit_seeds=self._transit_seeds,
            solution_count=self._solution_count,
            neighbor_confidence=self._neighbor_confidence,
            seed_joints=self._seeds,
            joint_margin=self._joint_margin,
            manipulability=self._manipulability,
        )
        if self._lift_clearance is not None:
            payload["lift_clearance"] = self._lift_clearance
        if self._branch_kind is not None:
            payload["branch_kind"] = self._branch_kind
        if self._transit_lift is not None:
            payload["transit_lift"] = self._transit_lift
        if self._transit_target is not None:
            payload["transit_target"] = self._transit_target
        payload.update(self._branch_quality)
        np.savez_compressed(npz_path, **payload)
        os.makedirs(os.path.dirname(meta_path) or ".", exist_ok=True)
        saved_meta = dict(self._meta)
        if self._contract is not None:
            saved_meta["atlas_version"] = "3.0"
            saved_meta["schema_version"] = 3
        else:
            saved_meta["atlas_version"] = "2.0"
            saved_meta["schema_version"] = 2
        with open(meta_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(
                saved_meta, f, default_flow_style=False, sort_keys=False)

    @classmethod
    def from_builder(cls, *args, **kwargs):
        """Create from builder arrays using either the v1 or v2 signature.

        V1 positional signature:
          reachable, contact_ik, transit_ik, seeds, joint_margin,
          manipulability, meta

        V2 callers should use keyword arguments matching the saved array names.
        A full 11-argument v2 positional signature is also accepted.
        """
        if args:
            v1_names = (
                "reachable", "contact_ik", "transit_ik", "seed_joints",
                "joint_margin", "manipulability", "meta")
            v2_names = (
                "status", "opening_connected", "contact_ik", "transit_ik",
                "contact_seeds", "transit_seeds", "solution_count",
                "joint_margin", "manipulability", "neighbor_confidence",
                "meta")
            v2_only = {
                "status", "opening_connected", "contact_seeds",
                "transit_seeds", "solution_count", "neighbor_confidence",
            }
            names = (
                v2_names if len(args) > len(v1_names) or
                v2_only.intersection(kwargs) else v1_names)
            if len(args) > len(names):
                raise TypeError(
                    "too many positional arguments for from_builder")
            values = dict(kwargs)
            for name, value in zip(names, args):
                if name in values:
                    raise TypeError(
                        "from_builder got multiple values for %s" % name)
                values[name] = value
            kwargs = values

        values = dict(kwargs)
        if "seeds" in values and "seed_joints" not in values:
            values["seed_joints"] = values.pop("seeds")
        try:
            meta = values.pop("meta")
        except KeyError:
            raise TypeError("from_builder requires meta")
        if "status" not in values and "reachable" not in values:
            raise TypeError("from_builder requires status or reachable")
        data = values
        return cls(data, meta)

    # ── Version Verification ─────────────────────────────────────────

    def verify_version(self, scene_tf_hash=None, urdf_hash=None):
        """Check if the atlas matches the current scene/robot.

        Returns (ok: bool, message: str).
        """
        deps = self._meta.get("dependencies", {})
        if scene_tf_hash is not None:
            stored = deps.get("scene_tf_hash", "")
            if stored and stored != scene_tf_hash:
                return False, "scene_tf hash mismatch (atlas=%s, current=%s)" % (
                    stored[:8], scene_tf_hash[:8])
        if urdf_hash is not None:
            stored = deps.get("urdf_hash", "")
            if stored and stored != urdf_hash:
                return False, "urdf hash mismatch (atlas=%s, current=%s)" % (
                    stored[:8], urdf_hash[:8])
        return True, "ok"

    # ── Query ────────────────────────────────────────────────────────

    def _nearest_yaw_index(self, yaw):
        """Return (nearest-bin index, wrapped angular error)."""
        best_i, best_d = 0, float("inf")
        for i, yb in enumerate(self._yaw_bins):
            d = abs((float(yaw) - yb + math.pi) % (2.0 * math.pi) - math.pi)
            if d < best_d:
                best_d, best_i = d, i
        return best_i, best_d

    def _cell_indices(self, x, y, z):
        """Convert container_link coords to grid indices.

        Returns (ix, iy, iz) or None if out of bounds.
        """
        ix = int(math.floor((x - self._origin[0]) / self._resolution))
        iy = int(math.floor((y - self._origin[1]) / self._resolution))
        iz = int(math.floor((z - self._origin[2]) / self._resolution))
        if not (0 <= ix < self._nx and 0 <= iy < self._ny and 0 <= iz < self._nz):
            return None
        return ix, iy, iz

    def _empty_result(self, reason, yaw_error=float("nan")):
        return QueryResult(
            UNKNOWN, False, [], [], 0, float("nan"), float("nan"), 0.0,
            False, 0.0, reason, None, yaw_error)

    def _is_interior(self, x, y, z, ix, iy, iz):
        """Require both an interior grid cell and distance from cell faces."""
        if not (0 < ix < self._nx - 1 and
                0 < iy < self._ny - 1 and
                0 < iz < self._nz - 1):
            return False
        fractions = (
            (x - self._origin[0]) / self._resolution - ix,
            (y - self._origin[1]) / self._resolution - iy,
            (z - self._origin[2]) / self._resolution - iz,
        )
        margin = min(max(self._interior_fraction, 0.0), 0.499999)
        return all(margin <= fraction <= 1.0 - margin
                   for fraction in fractions)

    def _seeds_for(self, array, idx, enabled, count):
        if not enabled or self._nseed == 0:
            return []
        used = min(max(int(count), 1), self._nseed)
        return [list(seed) for seed in array[idx][:used]]

    def query(self, x, y, z, yaw=0.0, yaw_tolerance=None):
        """Query one contact pose and return a schema-v2 ``QueryResult``.

        Out-of-bounds positions and yaw misses are UNKNOWN.  Hard rejection is
        deliberately limited to high-confidence UNREACHABLE samples strictly
        inside both the atlas grid and their cell.
        """
        idx3 = self._cell_indices(x, y, z)
        if idx3 is None:
            return self._empty_result("out_of_bounds")

        iyaw, yaw_error = self._nearest_yaw_index(yaw)
        tolerance = (
            self._yaw_tolerance if yaw_tolerance is None
            else float(yaw_tolerance))
        if yaw_error > tolerance:
            return self._empty_result("yaw_mismatch", yaw_error)

        ix, iy, iz = idx3
        idx = (ix, iy, iz, iyaw)
        status = int(self._status[idx])
        count = int(self._solution_count[idx])
        confidence = float(self._neighbor_confidence[idx])
        hard_reject_safe = (
            status == UNREACHABLE and
            confidence >= self._hard_reject_min_confidence and
            self._is_interior(x, y, z, ix, iy, iz))
        score = {
            UNKNOWN: 0.0,
            UNREACHABLE: -1.0,
            MARGINAL: 0.5,
            REACHABLE: 1.0,
        }[status]
        return QueryResult(
            status=status,
            opening_connected=bool(self._opening_connected[idx]),
            contact_seeds=self._seeds_for(
                self._contact_seeds, idx, self._contact_ik[idx], count),
            transit_seeds=self._seeds_for(
                self._transit_seeds, idx, self._transit_ik[idx], count),
            solution_count=count,
            joint_margin=float(self._joint_margin[idx]),
            manipulability=float(self._manipulability[idx]),
            neighbor_confidence=confidence,
            hard_reject_safe=hard_reject_safe,
            score=score,
            reason=STATUS_NAMES[status],
            indices=idx,
            yaw_error=yaw_error,
        )

    def branch_proposals(self, point, yaw, source):
        """Qualified reader's paired-array accessor; legacy query is unchanged.

        Preserve storage indices and each transit's actual target. Qualification
        and immutable artifact identity belong to AtlasProposalReader.
        """
        from luggage_planning.atlas.proposals import proposals_from_cell
        return proposals_from_cell(self, point, yaw, source)

    def is_reachable(self, x, y, z, yaw=0.0):
        """O(1) lookup: is (x,y,z,yaw) reachable?

        Args:
            x, y, z: position in container_link frame.
            yaw: orientation yaw (rad). Snapped to nearest bin.

        Returns:
            (reachable: bool, seed_joints: list[float] or None)
        """
        # Infinite yaw tolerance preserves the v1 nearest-bin behavior. On a
        # directed artifact both pi-equivalent branches are consulted: the
        # tool yaw and its pi twin are distinct concrete poses, and the
        # pi-symmetric question "is this grasp reachable from either side"
        # is answered here rather than by folding the artifact.
        result, _all_hard = self.query_pi_equivalents(
            x, y, z, yaw, float("inf"))
        reachable = result.status in (MARGINAL, REACHABLE)
        seed = result.contact_seeds[0] if result.contact_seeds else None
        return reachable, seed

    def query_pi_equivalents(self, x, y, z, yaw, yaw_tolerance=None):
        """Best directed verdict over the yaw and its pi twin.

        Returns ``(best_result, all_hard_reject)``. A v1 artifact (no
        contract block) answers with the single folded query and its own
        ``hard_reject_safe``. On a directed artifact the two pi-equivalent
        grasps are distinct concrete branches: the best verdict prefers a
        reachable status, then a seeded one, then the higher status (ties
        keep the named yaw's branch), and ``all_hard_reject`` is true only
        when BOTH branches are confidently unreachable interior cells -- a
        failed branch never certifies its pi twin unreachable.
        """
        first = self.query(x, y, z, yaw, yaw_tolerance=yaw_tolerance)
        if self._contract is None:
            return first, bool(first.hard_reject_safe)
        second = self.query(x, y, z, float(yaw) + math.pi,
                            yaw_tolerance=yaw_tolerance)

        def rank(result):
            return (
                1 if result.status in (MARGINAL, REACHABLE) else 0,
                1 if (result.contact_seeds or result.transit_seeds) else 0,
                int(result.status),
            )

        best = first if rank(first) >= rank(second) else second
        return best, bool(first.hard_reject_safe and second.hard_reject_safe)

    def is_marginal(self, x, y, z, yaw=0.0, threshold=0.1):
        """Check if a cell is marginal by status or joint-limit margin."""
        idx = self._cell_indices(x, y, z)
        if idx is None:
            return False
        ix, iy, iz = idx
        iyaw, _ = self._nearest_yaw_index(yaw)
        cell = (ix, iy, iz, iyaw)
        if int(self._status[cell]) == MARGINAL:
            return True
        return bool(self._reachable[cell]) and \
            float(self._joint_margin[cell]) < threshold

    def filter_candidates(self, candidates, x_key="center_x",
                          y_key="center_y", z_key="center_z",
                          yaw_key="yaw"):
        """Batch-filter placement candidates.

        Annotates each candidate with:
            atlas_reachable: bool
            atlas_seed: list[float] or None
            atlas_reason: "ok" | "atlas_unreachable" | "out_of_bounds"

        Returns (reachable_list, unreachable_list).
        """
        reachable_list, unreachable_list = [], []
        for cand in candidates:
            x = cand.get(x_key, 0.0)
            y = cand.get(y_key, 0.0)
            z = cand.get(z_key, 0.0)
            yaw = cand.get(yaw_key, 0.0)
            result = self.query_pi_equivalents(x, y, z, yaw, float("inf"))[0]
            ok = result.status in (MARGINAL, REACHABLE)
            seed = result.contact_seeds[0] if result.contact_seeds else None
            cand["atlas_reachable"] = ok
            cand["atlas_seed"] = seed
            cand["atlas_status"] = result.status
            cand["atlas_status_name"] = STATUS_NAMES[result.status]
            cand["atlas_opening_connected"] = result.opening_connected
            cand["contact_atlas_seeds"] = result.contact_seeds
            cand["transit_atlas_seeds"] = result.transit_seeds
            cand["atlas_solution_count"] = result.solution_count
            cand["atlas_joint_margin"] = result.joint_margin
            cand["atlas_manipulability"] = result.manipulability
            cand["atlas_neighbor_confidence"] = result.neighbor_confidence
            cand["atlas_hard_reject_safe"] = result.hard_reject_safe
            cand["reachability_prior"] = result.score
            if ok:
                cand["atlas_reason"] = (
                    "atlas_marginal" if result.status == MARGINAL else "ok")
            elif result.status == UNREACHABLE:
                cand["atlas_reason"] = "atlas_unreachable"
            else:
                cand["atlas_reason"] = result.reason
            if ok:
                reachable_list.append(cand)
            else:
                unreachable_list.append(cand)
        return reachable_list, unreachable_list

    def annotate_candidates(self, candidates, x_key="center_x",
                            y_key="center_y", z_key="center_z",
                            yaw_key="yaw"):
        """Annotate candidates and return (accepted, safely_rejected).

        UNKNOWN, MARGINAL, and non-confident UNREACHABLE candidates remain in
        the accepted list for an online IK fallback.
        """
        accepted, rejected = [], []
        for cand in candidates:
            result, all_hard_reject = self.query_pi_equivalents(
                cand.get(x_key, 0.0), cand.get(y_key, 0.0),
                cand.get(z_key, 0.0), cand.get(yaw_key, 0.0))
            cand["atlas_status"] = result.status
            cand["atlas_status_name"] = STATUS_NAMES[result.status]
            cand["atlas_hard_reject_safe"] = all_hard_reject
            cand["contact_atlas_seeds"] = result.contact_seeds
            cand["transit_atlas_seeds"] = result.transit_seeds
            cand["reachability_prior"] = result.score
            if all_hard_reject:
                rejected.append(cand)
            else:
                accepted.append(cand)
        return accepted, rejected

    # ── Info ─────────────────────────────────────────────────────────

    @property
    def meta(self):
        return self._meta

    @property
    def contract_record(self):
        """v2 directed-contract block, or None on a pi-folded v1 artifact."""
        return dict(self._contract) if self._contract is not None else None

    @property
    def directed(self):
        """True when the artifact stores directed 2pi concrete-tool bins."""
        return self._contract is not None

    @property
    def transit_lift(self):
        """Per-branch vertical transit lift (float32 grid + nseed) or None."""
        return None if self._transit_lift is None else self._transit_lift

    @property
    def transit_target(self):
        """Exact container-frame transit target per branch (grid+nseed,3)."""
        return None if self._transit_target is None else self._transit_target

    @property
    def yaw_bins(self):
        return list(self._yaw_bins)

    @property
    def resolution(self):
        return self._resolution

    @property
    def grid_size(self):
        return (self._nx, self._ny, self._nz, self._nyaw)

    @property
    def status(self):
        """Status grid ``(nx, ny, nz, nyaw)``. Treat as read-only.

        Exposed for query-layer neighbourhood reasoning (atlas_runtime
        QuerySemantics): a cell verdict must not stand when a neighbouring
        cell contradicts it.
        """
        return self._status

    def stats(self):
        """Return atlas statistics."""
        total = self._status.size
        reachable = int(np.count_nonzero(self._status == REACHABLE))
        marginal = int(np.count_nonzero(self._status == MARGINAL))
        unknown = int(np.count_nonzero(self._status == UNKNOWN))
        unreachable = int(np.count_nonzero(self._status == UNREACHABLE))
        return {
            "total_cells": total,
            "reachable_cells": reachable,
            "marginal_cells": marginal,
            "unknown_cells": unknown,
            "unreachable_cells": unreachable,
            "reachability_rate": (reachable + marginal) / max(1, total),
            "grid_size": list(self.grid_size),
            "resolution": self._resolution,
            "yaw_bins": self._yaw_bins,
            "nseed": self._nseed,
        }
