"""v5 RL: static margins vectorized over environments (for the reward and the critic).

Same definition as lib/contact.py (margins + FootContacts, used by tools/validate.py): the candidate contact points
are the bottoms of the foot collision primitives (toe pad corners, heel block corners, wheel bottoms), a point
touches when it is within `tol` of the ground (validate.py: 0.5 mm, any load), and the margin is measured along
the Y line (fore-aft) and the X line (lateral) through the CoM projection.

Hull-free: the upper / lower boundary of the convex hull of a point set on a line x = c is the max / min, over all
pairs of points whose x-span contains c, of the pair's segment at c (any segment between two points of the set lies
inside the hull, and the hull edge crossing the line is such a segment). With 20 candidate points this is 400 pairs
per environment, cheap on the GPU. When no pair crosses the line the margin is set to `miss` (contact.py: -1 m).
"""
from __future__ import annotations

import torch

from .contact import FootContacts


def quat_rotate(q: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """Rotate v (..., P, 3) by quaternions q (..., 4) in x y z w order."""
    x, y, z, w = q.unbind(-1)
    R = torch.stack([
        torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        torch.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        torch.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)
    return torch.einsum("...ij,...pj->...pi", R, v)


class VecMargins:
    def __init__(self, robot: dict, variant: str, device, tol: float = 0.0005, miss: float = -0.02):
        fc = FootContacts(robot, variant)
        zones = [torch.as_tensor(fc.zones[z], dtype=torch.float32, device=device) for z in sorted(fc.zones)]
        self.local = torch.cat(zones, 0)                           # (Pf, 3) in the foot frame
        self.outboard = fc.outboard                                # v19 (cad/v8): pad / sole zones sit outboard (m)
        self.wheel = variant == "wheel"
        if self.wheel:
            self.track, self.r = fc.track, fc.wheel_r
        self.tol, self.miss = tol, miss

    def points(self, foot_pos, foot_quat, wheel_pos=None):
        """World points (N, P, 3) of both feet: foot_pos (N, 2, 3), foot_quat (N, 2, 4), wheel_pos (N, 2, 3) or, v10,
        (N, 2, A, 3) with one centre per axle."""
        pts = []
        for k in range(2):
            loc = self.local.expand(foot_pos.shape[0], -1, -1)
            if self.outboard:                                      # v19: away from the robot centre (L at x < 0)
                ox = torch.zeros_like(loc)
                ox[..., 0] = torch.sign(foot_pos[:, k, 0]).unsqueeze(1) * self.outboard
                loc = loc + ox
            pts.append(quat_rotate(foot_quat[:, k], loc) + foot_pos[:, k].unsqueeze(1))
            if self.wheel:
                ax = quat_rotate(foot_quat[:, k], torch.tensor([[1.0, 0.0, 0.0]], device=foot_pos.device)
                                 .expand(foot_pos.shape[0], -1, -1))[:, 0]
                down = torch.tensor([0.0, 0.0, self.r], device=foot_pos.device)
                cs = wheel_pos[:, k] if wheel_pos.dim() == 4 else wheel_pos[:, k].unsqueeze(1)
                for a in range(cs.shape[1]):
                    c = cs[:, a]
                    pts.append(torch.stack([c - self.track * ax - down, c + self.track * ax - down], 1))
        return torch.cat(pts, 1)

    def _along(self, pts, mask, c, axis):
        """Margin along `axis` (1 = Y line, 0 = X line) through c = (cx, cy): (lo side, hi side)."""
        other = 1 - axis
        a_o, a_v = pts[..., other], pts[..., axis]                 # (N, P)
        oi, oj = a_o.unsqueeze(2), a_o.unsqueeze(1)
        vi, vj = a_v.unsqueeze(2), a_v.unsqueeze(1)
        co = c[:, other].view(-1, 1, 1)
        span = oj - oi
        ok = (mask.unsqueeze(2) & mask.unsqueeze(1) & (span.abs() > 1e-9)
              & (torch.minimum(oi, oj) <= co) & (co <= torch.maximum(oi, oj)))
        u = (co - oi) / torch.where(span.abs() > 1e-9, span, torch.ones_like(span))
        val = vi + u * (vj - vi)
        big = torch.full_like(val, 1e9)
        vmax = torch.where(ok, val, -big).flatten(1).max(1).values
        vmin = torch.where(ok, val, big).flatten(1).min(1).values
        hit = ok.flatten(1).any(1)
        cv = c[:, axis]
        lo = torch.where(hit, cv - vmin, torch.full_like(cv, self.miss))
        hi = torch.where(hit, vmax - cv, torch.full_like(cv, self.miss))
        return lo, hi

    def __call__(self, foot_pos, foot_quat, wheel_pos, com_xy):
        """dict of margins (m, N): back, front (Y line), left, right (X line), fore_aft, lateral (min of each pair)."""
        pts = self.points(foot_pos, foot_quat, wheel_pos)
        mask = pts[..., 2] < self.tol
        back, front = self._along(pts[..., :2], mask, com_xy, 1)
        left, right = self._along(pts[..., :2], mask, com_xy, 0)
        return {"back": back, "front": front, "left": left, "right": right,
                "fore_aft": torch.minimum(back, front), "lateral": torch.minimum(left, right),
                "n_touch": mask.sum(1)}
