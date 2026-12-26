"""Generate an idealized periodic centrifugal fan passage for OpenFOAM v2606.
All geometry parameters in mm. Z=0 pocket floor, Z positive toward motor.
"""

import argparse
import json
from pathlib import Path

import numpy as np


def header(name, kind="dictionary"):
    return f"""FoamFile
{{
    version 2.0;
    format ascii;
    class {kind};
    object {name};
}}
"""


def mid(a):
    return 0.5 * (a[1:] + a[:-1])


def layer_grid(a, b, low, high, step, growth=1.37):
    """Graded points in mm with bounds on either wall spacing, not a y+ model."""
    if min(b - a, low, high, step) <= 0:
        raise ValueError("Invalid wall spacing")
    for n in range(2, 401):
        powers = growth ** np.arange(n)
        sizes = np.minimum(np.minimum(low * powers, high * powers[::-1]), step)
        if sizes.sum() >= b - a:
            break
    else:
        raise ValueError("Layer count exceeded")
    return np.r_[a, a + (b - a) * np.cumsum(sizes)[:-1] / sizes.sum(), b]


def wall_layers(z, r, inner, gap, nose, roof, disc, tip, rad, top):
    """Extra layers around the back face, lip, vanes and stationary pocket.

    Keep the hub, MRF splits and the floor corners at the original stations.
    The theta distribution is unchanged to isolate meridional resolution.
    """
    h = float(inner)
    if not (0.003 <= h <= 0.06 and gap < nose < 0.6 < roof and rad < 17):
        raise ValueError("This wall study is for low, unshrouded vanes")
    spans = [
        (0.0, gap, h, h, 0.053),
        (gap, nose, h * 1.75, h * 2.5, 0.077),
        (nose, 0.60, h * 2.5, h * 2, 0.085),
        (0.60, roof, h * 2, max(0.042, h), 0.091),
        (roof, roof + disc, h * 3, h * 3, 0.17),
        (roof + disc, top, h, 0.054, 0.305),
    ]
    z = np.concatenate(
        [z[z < -1.0e-9], *[layer_grid(*s)[:-1] for s in spans], z[z > top - 1.0e-9]]
    )
    r = np.concatenate(
        [
            r[r < tip - 1.0e-9],
            layer_grid(tip, rad, 2.8 * h, 1.7 * h, 0.18)[:-1],
            layer_grid(rad, 17, h * 1.5, h * 4, 0.135)[:-1],
            r[r > 17 - 1.0e-9],
        ]
    )
    assert np.diff(z).min() > 0.001 and np.diff(r).min() > 0.001
    return z, r


def close_corner(r, z, th, pitch, b, center, w, root, R, roof, gap, foot, corner, lip):
    """Approximate the closed periphery by a continuous curvilinear grid.

    Offset both vane and rim toward the fluid at the root fillet. The
    in-plane radius at the upright blend is reduced by the same offset.
    The two wall normals are oblique due to backsweep, so each side of
    the vane has its own bisector. Approximate the local tangent geometry.
    """
    assert corner > foot and R - root > 5 * corner
    phi = (th - center[:, None] + pitch / 2) % pitch - pitch / 2
    cos_b = np.cos(b)
    sign = np.sign(phi)[:, :, None]
    radial = r[:, None, None]
    x = np.maximum((np.abs(phi) - w[:, None] / 2) * r[:, None] * cos_b, 0)[:, :, None]
    u = np.maximum(R - radial, 0)
    y = (roof - z)[None, None, :]
    fade = np.clip((r - root) / (foot + 0.25), 0, 1)
    half = (pitch - w) / 2 * r * cos_b
    # All root blends stop at the inner rim. Preserve the outside of
    # the cylinder and the whole stationary enclosure, even at z=roof.
    active = (r <= R + 1e-8)[:, None, None]
    f = np.minimum(fade * foot, 0.92 * half)[:, None, None] * active

    def step(a, b):
        delta = np.minimum(np.abs(a - b), f)
        v = f - 0.5 * delta - np.sqrt(0.5 * f**2 - 0.25 * delta**2)
        v *= np.clip(1 - np.minimum(a, b) / np.maximum(f - delta, 1e-12), 0, 1)
        return v * (b >= -1e-9) * (np.maximum(a, b) <= f)

    sx, su, sy = step(x, y), step(u, y), step(np.minimum(x, u), y)
    depth = np.clip(y + sy, 0, f)
    offset = f - np.sqrt(np.maximum(0, depth * (2 * f - depth)))
    gap_x = np.maximum(x + sx - offset, 0)
    gap_u = np.maximum(u + su - offset, 0)
    rho = corner - offset
    cross = -sign * np.sin(b)
    reach = rho * (1 - cross)
    delta = np.minimum(np.abs(gap_x - gap_u), reach)
    h = np.sqrt((1 + cross) * (0.5 * rho**2 - 0.25 * delta**2 / (1 - cross)))
    extra = rho - h - 0.5 * delta
    extra *= np.clip(
        1 - np.minimum(gap_x, gap_u) / np.maximum(reach - delta, 1e-12), 0, 1
    )
    # Keep all the stationary boundaries unchanged and fade below the tip.
    extra *= np.clip(z / gap, 0, 1)[None, None, :] * (y >= -1e-9)
    extra *= np.clip((R + lip - radial) / lip, 0, 1)
    radius = radial - su - extra
    yaw = -np.tan(b) * np.log(radius / radial)
    dw = 0.5 * w[:, None, None] * (radial / radius - 1)
    theta = (
        th[:, :, None]
        + yaw
        + sign
        * ((sx + extra) / (cos_b * radius) + dw * np.clip(1 - x / (2 * foot), 0, 1))
    )
    outside = r >= R + lip - 1e-8
    assert np.allclose(radius[outside], radial[outside], rtol=0, atol=1e-8)
    assert np.allclose(theta[outside], th[outside, :, None], rtol=0, atol=1e-8)
    assert np.allclose(sy[outside], 0)
    return 0.001 * np.stack(
        (radius * np.cos(theta), radius * np.sin(theta), z[None, None, :] - sy),
        axis=-1,
    )


def tapered_edge(r, z, root, end, lip, gap, foot_start, amount):
    """Screen a conical free edge of prescribed extension with fixed bow.

    The rim, when present, uses a flat lower face at the extended tip.
    All stationary surfaces and rotor surfaces above the fillet stay put.
    Arguments and return values use mm in the undeformed reference mesh.
    """
    stop = end + lip
    if not (root < end <= stop < 17 and foot_start > gap > amount > 0):
        raise ValueError("Invalid tapered edge extent")
    along = np.clip((r - root) / (end - root), 0, 1)
    along *= np.clip((17 - r) / (17 - stop), 0, 1)
    down = np.clip(np.minimum(z / gap, 1 - (z - gap) / (foot_start - gap)), 0, 1)
    return amount * along[:, None, None] * down[None, None, :]


def pocket_motion(r, z, gap, floor, pocket_bow):
    """Freeze a prescribed downward motion of the thin plate, with no rotor shift."""
    rr, down = np.asarray(pocket_bow, dtype=float).T
    if not (
        np.all(np.isfinite(down))
        and np.isclose(rr[0], 7)
        and np.isclose(rr[-1], 17)
        and np.min(np.diff(rr)) > 0
        and abs(down[-1]) < 1e-8
        and max(down) < floor
        and min(down) > -gap
    ):
        raise ValueError("Incompatible plate deflection")
    w = np.interp(r, rr, down, right=0.0)
    taper = np.interp(z, [-0.4 - floor, -0.4, 0.0, gap], [0.0, 1.0, 1.0, 0.0])
    return w[:, None, None] * taper[None, None, :]


def mesh(
    case,
    n,
    R,
    lean,
    root,
    shroud,
    gap,
    roof,
    t,
    scale,
    floor,
    outer,
    profile=False,
    annulus=False,
    mount=False,
    split=False,
    rise=0.0,
    band=0.65,
    shield=0.0,
    shoulder=None,
    deflection=None,
    disc_thickness=0.68,
    inset=0.28,
    compact=False,
    vane_fillet=0.0,
    nose_depth=0.60,
    hub_top=6.20,
    diffuser=None,
    diffuser_solid=True,
    sleeve=None,
    sleeve_solid=True,
    board_hole=False,
    board_open=True,
    wall_first_mm=None,
    hood=None,
    hood_solid=True,
    rim_depth=0.0,
    rim_solid=True,
    full_zone=False,
    tip_extension=0.0,
    corner_round=0.0,
    pocket_bow=None,
    **kw,
):
    # Structured hexahedra. One passage with the blade centered in the sector.
    # The cyclic cuts are away from the solid. Incoming air below the plate
    # enters the eye through the annulus around a small free-slip core.
    # Short unshrouded rotors may place the end of the hub exactly
    # at the upper surface of the fixed plate. Keep this grid break.
    flush_nose = (
        profile and not shroud and abs(roof - 1.2) < 1e-8 and abs(gap - 0.30) < 1e-8
    )
    if not (
        2.1 < root < 7 < R < 17 < outer
        and 0 < gap < 0.60
        and (
            gap + 1 < roof < 5.55
            or flush_nose
            or (
                profile
                and not shroud
                and roof < 5.55
                and roof - gap >= (0.64 if compact else 0.90) - 1e-9
                and (compact or roof >= 1.2)
            )
        )
        and (shroud == 0 or 7 < shroud <= R)
    ):
        raise ValueError("Unsupported passage dimensions")
    if mount and not (annulus and split):
        raise ValueError(
            "Y mount requires the full annulus and a stationary outer region"
        )
    d = case / "constant/polyMesh"
    d.mkdir(parents=True, exist_ok=True)
    pitch = 2 * np.pi / n

    def axis(vals):
        v = [vals[0]]
        for end, steps, bias in vals[1:]:
            if end <= v[-1] + 1e-8:
                continue
            s = np.linspace(0, 1, max(1, round(steps * scale)) + 1)[1:]
            s -= bias * np.sin(2 * np.pi * s) / (2 * np.pi)
            v.extend(v[-1] + (end - v[-1]) * s)
        return np.array(v)

    # Profile runs resolve the disk lip, central nose and PCB elevations.
    # Square-ended blades and cylindrical hub are still idealizations.
    lip = inset if profile else 0.0
    disc = disc_thickness if profile else 0.65
    assert 0.50 <= disc and roof + disc < hub_top < 6.40
    nose = roof - nose_depth if profile else min(2.2, roof - 0.35)
    pcb = 10.60 if profile else 9.60
    if R + lip >= 17 or (shroud and nose <= gap + band):
        raise ValueError("Check the grid at the disk lip or hub nose")
    if shield and not (split and 0.45 < shield < hub_top - roof - disc - 0.25):
        raise ValueError("Check axial offset for the optional stationary cover")
    # Where the blade extends under the motor, include both radial breaks.
    inner = [(3.5, 4, 0.1), (root, 5, 0.22)]
    if root < 3.5:
        inner = [(root, 4, 0.22), (3.5, 3, 0.10)]
    if board_hole:
        # Main PCB: diameter 8 around a diameter 7 motor. Extend the grid
        # through the 0.8 mm board and discharge to the same ambient patch.
        assert profile and split and root > 4.10
        inner = [(3.5, 4, 0.1), (4.0, 4, 0.28), (root, 4, 0.22)]
    runout_radius = 17
    annular_breaks = [(17, 4, 0.2)]
    if diffuser is not None:
        # Pair the ideal stationary ring with a no-ring control on the same grid.
        ri, ro, underside = diffuser
        assert split and not shield and R + lip + 0.35 <= ri < ro <= 16.8
        assert 0.8 <= underside < 5.5
        runout_radius = ri
        annular_breaks = [
            (ri, 5, 0.24),
            (ro, max(4, round((ro - ri) / 0.24)), 0.25),
            (17, 3, 0.10),
        ]
    if sleeve is not None:
        # A second, fixed cylinder on the pocket floor. The lower face
        # contacts the plate. Keep the radial and axial breaks in the
        # control case too, including the taper of the disk displacement.
        inner_wall, outer_wall, wall_height = sleeve
        if not (
            compact
            and profile
            and split
            and not (shroud or shield or hood or diffuser)
            and pocket_bow is None
            and not (wall_first_mm or tip_extension)
            and inner_wall >= R + lip + 0.40
            and outer_wall - inner_wall >= 0.60
            and outer_wall <= 16.90
            and 0.65 <= wall_height <= 6.2
        ):
            raise ValueError("Check the stationary sleeve and adjacent clearances")
        runout_radius = inner_wall
        annular_breaks = [
            (inner_wall, max(5, round((inner_wall - R - lip) / 0.18)), 0.24),
            (outer_wall, 4, 0.2),
            (17, max(2, round((17 - outer_wall) / 0.22)), 0.12),
        ]
    r = axis(
        [
            0.45,
            (2.1, 5, 0.25),
            *(inner if split else [(root, 8, 0.32)]),
            (7.0, 5, 0.22),
            (
                shroud if shroud > 7 else R,
                max(4, round(((shroud if shroud > 7 else R) - 7) / 0.33)),
                0.45,
            ),
            (R, max(4, round((R - shroud) / 0.33)), 0.45),
            (R + lip, 2, 0.12),
            *annular_breaks,
            (outer, 12, 0.32),
        ]
    )
    span = [
        (0.6, 2, 0),
        (gap + band, 2, 0),
        (nose, max(2, round(4 * (nose - gap - band))), 0.35),
        (roof, 5 if flush_nose else max(3, round((roof - 2.2) / 0.22)), 0.45),
    ]
    if compact:
        # Keep both the stationary lip and hub underside, even if the
        # hub projects below Z=.60. Duplicate breaks are removed by axis().
        assert profile and not shroud
        span = []
        previous = gap
        for end in sorted([0.60, nose, roof]):
            span.append((end, max(1, round((end - previous) / 0.117)), 0.38))
            previous = end
    z = axis(
        [
            -floor - 0.4,
            (-0.4, 6, 0.48),
            (0, 2, 0),
            (gap, 5, 0.23),
            *span,
            (roof + disc, 3, 0.12),
            *(
                [(roof + disc + shield, max(4, round(shield / 0.22)), 0.42)]
                if shield
                else []
            ),
            (hub_top, max(3, round((hub_top - roof - disc - shield) / 0.30)), 0.3),
            *(
                [(6.4, 1, 0), (6.6, 1, 0), (7.6, 3, 0.12), (pcb, 7, 0.45)]
                if split
                else [(6.6, 2, 0), (pcb, 9, 0.5)]
            ),
        ]
    )
    if sleeve is not None:
        difference = min(abs(z - wall_height))
        if 1e-8 < difference < 0.05:
            raise ValueError("Move the sleeve end away from a nearly coincident plane")
        if difference > 1e-8:
            z = np.sort(np.append(z, wall_height))
    if rim_depth:
        # Optional circumferential return from the outer disc edge, rotating
        # with the vanes. Set rim_solid=False to retain the matched grid only.
        assert not shroud and profile and 0.6 <= lip <= 1.5 and not diffuser
        assert 0 < rim_depth <= roof - gap + 1e-8
        rim_lower = roof - rim_depth
        if np.min(abs(z - rim_lower)) > 1e-8:
            if np.min(abs(z - rim_lower)) < 0.045:
                raise ValueError("Choose another grid break for the rim")
            z = np.sort(np.r_[z, rim_lower])
    if wall_first_mm:
        assert (
            profile
            and split
            and compact
            and shroud == 0
            and diffuser is None
            and not shield
            and not hood
        )
        z, r = wall_layers(
            z, r, wall_first_mm, gap, nose, roof, disc, R, R + lip, hub_top
        )
    if hood:
        # The underside follows the mesh layer above the disc. This ideal
        # upper cover extends between specified radial grid lines to the
        # underside of the mount. Keep a matched mesh when disabling it.
        assert split and profile and compact and not shield and not diffuser
        inner_cap, outer_cap, offset = hood
        assert 6.5 <= inner_cap < outer_cap < 17 and 0.4 < offset < 4
        assert all(np.min(abs(r - v)) < 1e-8 for v in [inner_cap, outer_cap])
        level = roof + disc + offset
        select = abs(z - level).argmin()
        if abs(z[select] - level) < 0.075:
            z[select] = level
        else:
            z = np.sort(np.r_[z, level])
    if board_hole:
        z = np.r_[z, axis([pcb, (pcb + 0.8, 5, 0.32)])[1:]]
    if diffuser is not None:
        if np.min(abs(z - underside)) < 0.055:
            underside = z[np.argmin(abs(z - underside))]
        else:
            z = np.sort(np.append(z, underside))
    b = np.deg2rad(lean)
    # local logarithmic spiral for the vanes, frozen outside blade radii
    rr = np.clip(r, root, R)
    center = -np.tan(b) * np.log(rr / root)
    w = (t / np.cos(b)) / rr
    assert w.max() < pitch * 0.78
    # Cluster at the blade to resolve the compound curvature at the rim.
    # Use the original angular grid for the unlayered comparisons.
    bias = 0.57 if corner_round and wall_first_mm else 0.48
    u = axis([0, (1, max(6, round(10 * 12 / n)), bias)])
    a = -pitch / 2 + u[None, :] * (pitch - w[:, None]) / 2
    m = len(u) - 1
    v = np.linspace(-0.5, 0.5, max(2, round(3 * scale)) + 1)[1:-1]
    th = np.hstack((a, w[:, None] * v, -a[:, ::-1])) + center[:, None]
    stride = th.shape[1] - 1
    if annulus:
        th = np.hstack(
            [th[:, :-1] + i * pitch for i in range(n)] + [th[:, :1] + 2 * np.pi]
        )
    nt = th.shape[1] - 1
    X = r[:, None] * np.exp(1j * th)
    xyz = (
        np.stack(
            np.broadcast_arrays(
                X.real[:, :, None], X.imag[:, :, None], z[None, None, :]
            ),
            axis=-1,
        )
        * 0.001
    )
    if corner_round:
        assert np.isclose(rim_depth, roof - gap) and rim_solid and vane_fillet
        xyz = close_corner(
            r,
            z,
            th,
            pitch,
            b,
            center,
            w,
            root,
            R,
            roof,
            gap,
            vane_fillet,
            corner_round,
            lip,
        )
    elif vane_fillet:
        # In the blade cross-section map a sharp corner (x,y) of the passage
        # onto a quarter circle by moving points diagonally into the fluid.
        # x = distance from blade side normal to its approximate centreline,
        # y = distance below disk. Fade out before the two square-ended caps.
        assert profile and not shroud and 0 < vane_fillet < roof - gap
        phi = (th - center[:, None] + pitch / 2) % pitch - pitch / 2
        cos_b = np.cos(b)
        x = np.maximum((np.abs(phi) - w[:, None] / 2) * r[:, None] * cos_b, 0)
        y = roof - z
        runout = np.clip(np.minimum(r - root, R - r) / (vane_fillet + 0.25), 0, 1)
        half_gap = (pitch - w) / 2 * r * cos_b
        f = np.minimum(runout * vane_fillet, 0.92 * half_gap)[:, None, None]
        xx, yy = x[:, :, None], y[None, None, :]
        a0 = np.minimum(np.abs(xx - yy), f)
        shift = f - 0.5 * a0 - np.sqrt(0.5 * f**2 - 0.25 * a0**2)
        shift *= np.clip(1 - np.minimum(xx, yy) / np.maximum(f - a0, 1e-12), 0, 1)
        shift *= (yy >= -1e-9) & (np.maximum(xx, yy) <= f)
        rot = np.sign(phi)[:, :, None] * shift / (cos_b * r[:, None, None])
        xyz[..., 0] = X.real[:, :, None] * 0.001 * np.cos(rot) - X.imag[
            :, :, None
        ] * 0.001 * np.sin(rot)
        xyz[..., 1] = X.imag[:, :, None] * 0.001 * np.cos(rot) + X.real[
            :, :, None
        ] * 0.001 * np.sin(rot)
        xyz[..., 2] -= 0.001 * shift
    if rise:
        # Sensitivity to a conical approximation of out-of-plane bow measured
        # between the hub and rim. Keep the stationary plate and mount fixed.
        if deflection:
            # One feedback step. Sector-averaged displacements from deform.py.
            # Preserve the stationary plate, mount and pocket wall. Interpolate
            # the radial expansion between the blade tip face and the disc.
            station, axial, low, high = np.array(deflection).T
            assert profile and not shield and np.isclose(rise, axial[-1])
            bow = np.interp(r, station, axial)
            mix = np.clip((z - gap) / (roof - gap), 0, 1)
            ur = np.interp(r, station, low)[:, None] * (1 - mix)
            ur += np.interp(r, station, high)[:, None] * mix
            ur *= np.clip((runout_radius - r) / (runout_radius - R - lip), 0, 1)[
                :, None
            ]
            ur *= np.clip(
                np.minimum(z / gap, (hub_top - z) / (hub_top - roof - disc)), 0, 1
            )
            xyz[:, :, :, :2] *= (1 + ur / r[:, None])[:, None, :, None]
        else:
            bow = rise * np.clip((r - 2.1) / (R + lip - 2.1), 0, 1)
        bow *= np.clip((runout_radius - r) / (runout_radius - R - lip), 0, 1)
        weight = np.clip(
            np.minimum(z / gap, (hub_top - z) / (hub_top - roof - disc)), 0, 1
        )
        if shield:
            weight = np.minimum(
                weight, np.clip((roof + disc + shield - z) / shield, 0, 1)
            )
        xyz[:, :, :, 2] += 0.001 * bow[:, None, None] * weight[None, None, :]
    if tip_extension:
        # Lower the blade toward the pocket floor with a conical tip.
        # In the initial screen hold the previously computed bow fixed.
        # Avoid altering the disc, root fillet, hub, or stationary floor.
        assert not (shroud or hood or shield or diffuser)
        if rim_depth:
            assert rim_solid and np.isclose(rim_depth, roof - gap)
        xyz[..., 2] -= 0.001 * tapered_edge(
            r,
            z,
            root,
            R,
            lip if rim_depth else 0.0,
            gap,
            roof - vane_fillet,
            tip_extension,
        )
        assert np.min(np.diff(xyz[..., 2], axis=2)) > 0
    if shoulder is not None:
        # Retain the actual cubic hub shoulder of the CAD section. Extend
        # the disc mesh only towards the motor, keeping the end of the hub fixed.
        height, control, radius, end = shoulder
        assert not shield and height < hub_top - roof - disc
        u = np.linspace(0.0, 1.0, 1025)
        v = 1 - u
        radius_curve = (
            (v**3 + 3 * u * v**2) * 2.10 + 3 * u * u * v * radius + u**3 * end
        )
        high = v**3 * height + 3 * u * v**2 * control
        fillet = np.interp(r, radius_curve, high)
        ramp = np.clip(
            np.minimum((z - roof) / disc, (hub_top - z) / (hub_top - roof - disc)), 0, 1
        )
        xyz[:, :, :, 2] += 0.001 * fillet[:, None, None] * ramp[None, None, :]
        assert np.min(np.diff(xyz[:, :, :, 2], axis=2)) > 0
    if pocket_bow is not None:
        xyz[..., 2] -= 0.001 * pocket_motion(r, z, gap, floor, pocket_bow)
        assert np.min(np.diff(xyz[..., 2], axis=2)) > 0
    rad = mid(r)[:, None, None]
    h = mid(z)[None, None, :]
    j = (np.arange(nt) % stride)[None, :, None]
    stat = ((rad > 7) & (h > -0.4) & (h < 0)) | ((rad > 17) & (h > -0.4) & (h < 0.6))
    stat |= (rad < 3.5) & (h > 6.6)
    if board_hole:
        stat |= (h > pcb) & ((rad > 4.0) | (not board_open))
    if hood and hood_solid:
        stat |= (rad > inner_cap) & (rad < outer_cap) & (h > level) & (h < 6.60)
    if sleeve is not None and sleeve_solid:
        stat |= (rad > inner_wall) & (rad < outer_wall) & (h > 0) & (h < wall_height)
    if diffuser is not None and diffuser_solid:
        stat |= (rad > ri) & (rad < ro) & (h > underside) & (h < 6.6)
    if shield:
        # Stationary annulus bonded beneath the mount. Inner radius 7 mm
        # clears the hub and isolates most of the rotating disc's upper face.
        stat = stat | (
            (rad > 7) & (rad < R + lip) & (h > roof + disc + shield) & (h < 6.60)
        )
    if mount:
        # Voxelized midplane silhouette taken from the mounted STEP, mm.
        # Omit the two small fastening holes and the front end beyond the domain.
        midplane = 0.25 * (X[1:, 1:] + X[:-1, 1:] + X[1:, :-1] + X[:-1, :-1])
        x, y = abs(midplane.real), midplane.imag
        centre = (x < 1.75) & (y > 0)
        sides = (
            (x > 2.554)
            & (x < 18.5)
            & (y > -2.393 - (x - 2.554) * 7.149 / 12.946)
            & (y < 0.290 - (x - 3.488) * 8.290 / 15.012)
        )
        feet = (x > 15.50) & (x < 18.50) & (y > -12.0) & (y < -8.0)
        stat = stat | ((centre | sides | feet)[:, :, None] & (h > 6.6) & (h < 7.6))
    base = (rad <= R + lip) & (h > roof) & (h < roof + disc)
    hub = (rad < 2.1) & (h > nose) & (h < hub_top)
    ring = (rad > 7) & (rad < shroud) & (h > gap) & (h < gap + band)
    vane = (
        (rad > root) & (rad < R) & (j >= m) & (j < stride - m) & (h > gap) & (h < roof)
    )
    rotor = base | hub | ring | vane
    if rim_depth and rim_solid:
        rotor |= (rad > R) & (rad < R + lip) & (h > rim_lower) & (h < roof)
    fluid = ~(stat | rotor)
    cells = np.argwhere(fluid)
    ids = np.full(fluid.shape, -1, dtype=int)
    ids[fluid] = np.arange(len(cells))
    cv = np.array(
        [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
            [0, 0, 1],
            [1, 0, 1],
            [1, 1, 1],
            [0, 1, 1],
        ]
    )
    corners = (cells[:, None, :] + cv).transpose(2, 0, 1)
    if annulus:
        corners[1] %= nt
    pids = np.ravel_multi_index(corners, xyz.shape[:3])
    used, connect = np.unique(pids.ravel(), return_inverse=True)
    p = xyz.reshape(-1, 3)[used]
    connect = connect.reshape(-1, 8)
    patches = ["rotor", "stationary", "core", "inlet", "outlet", "sideA", "sideB"]
    if annulus:
        patches = patches[:-2]
    face_ids = [
        [0, 4, 7, 3],
        [1, 2, 6, 5],
        [0, 1, 5, 4],
        [3, 7, 6, 2],
        [0, 3, 2, 1],
        [4, 5, 6, 7],
    ]
    sets = []
    for k, f in enumerate(face_ids):
        c = cells.copy()
        c[:, k // 2] += 1 if k % 2 else -1
        if annulus:
            c[:, 1] %= nt
        inside = np.all((c >= 0) & (c < np.array(ids.shape)), axis=1)
        other = np.full(len(c), -1, dtype=int)
        other[inside] = ids[tuple(c[inside].T)]
        # numbers 1..7 label boundary patches
        patch = np.zeros(len(c), dtype=int)
        wall = (other < 0) & inside
        patch[wall] = np.where(rotor[tuple(c[wall].T)], 1, 2)
        patch[~inside] = [3, 5, 6, 7, 2, 2][k]
        if k == 5 and board_hole and board_open:
            patch[~inside] = 5
        if k == 1:
            patch[(~inside) & (mid(z)[cells[:, 2]] < -0.4)] = 4
        select = (other > np.arange(len(c))) | (patch > 0)
        sets.append(
            np.column_stack(
                (
                    patch[select],
                    np.flatnonzero(select),
                    other[select],
                    connect[select][:, f],
                )
            )
        )
    faces = np.vstack(sets)
    faces = faces[np.lexsort((faces[:, 2], faces[:, 1], faces[:, 0]))]
    internal = (faces[:, 0] == 0).sum()

    def write(name, kind, values, fmt):
        with (d / name).open("w") as f:
            f.write(header(name, kind) + str(len(values)) + "\n(\n")
            np.savetxt(f, values, fmt=fmt)
            f.write(")\n")

    write("points", "vectorField", p, "(%.12g %.12g %.12g)")
    write("faces", "faceList", faces[:, 3:], "4(%d %d %d %d)")
    write("owner", "labelList", faces[:, 1], "%i")
    write("neighbour", "labelList", faces[:internal, 2], "%i")
    with (d / "boundary").open("w") as f:
        f.write(header("boundary", "polyBoundaryMesh") + str(len(patches)) + "\n(\n")
        for i, name in enumerate(patches, 1):
            idx = np.flatnonzero(faces[:, 0] == i)
            kind = ["wall", "wall", "patch", "patch", "patch", "cyclic", "cyclic"][
                i - 1
            ]
            f.write(
                f"{name}\n{{\ntype {kind};\nnFaces {len(idx)};\nstartFace {idx.min()};\n"
            )
            if kind == "cyclic":
                f.write(
                    f"neighbourPatch {patches[12 - i]};\ntransform rotational;\nrotationAxis (0 0 1);\nrotationCentre (0 0 0);\n"
                )
            f.write("}\n")
        f.write(")\n")
    zone = np.arange(len(cells))
    if full_zone and (annulus or mount):
        raise ValueError("The all-cell control requires an axisymmetric housing")
    if split and not full_zone:
        zone = zone[
            (mid(r)[cells[:, 0]] < 17)
            & (mid(z)[cells[:, 2]] < 6.4)
            & (mid(z)[cells[:, 2]] > -0.4)
        ]
    with (d / "cellZones").open("w") as f:
        f.write(
            header("cellZones", "regIOobject")
            + "1\n(\nspinning\n{\ntype cellZone;\ncellLabels List<label>\n"
        )
        f.write(str(len(zone)) + "\n(\n")
        np.savetxt(f, zone, fmt="%d")
        f.write(");\n}\n)\n")
    np.savez_compressed(case / "grid.npz", r=r, z=z, th=th, ids=ids)
    print(f"{case}  {len(cells)} cells")


def setup(case, n, rpm, q, steps, laminar, order, annulus=False, **kw):
    if annulus:
        n = 1

    def put(name, s, kind="dictionary"):
        path = case / name
        path.parent.mkdir(exist_ok=True, parents=True)
        if annulus:
            s = s.replace(
                "    sideA { type cyclic; }\n    sideB { type cyclic; }\n", ""
            )
        path.write_text(header(path.name, kind) + s)

    put(
        "system/controlDict",
        f"""
application simpleFoam;
startFrom latestTime;
startTime 0;
stopAt endTime;
endTime {steps};
deltaT 1;
writeControl timeStep;
writeInterval {steps};
writeFormat ascii;
writePrecision 9;
runTimeModifiable false;
functions
{{
    torque
    {{
        type forces;
        libs ("libforces.so");
        patches (rotor);
        writeControl timeStep;
        writeInterval 10;
        rho rhoInf;
        rhoInf 1.20;
        CofR (0 0 0);
        log false;
    }}
    pressure
    {{
        type surfaceFieldValue;
        libs ("libfieldFunctionObjects.so");
        writeControl timeStep;
        writeInterval 10;
        regionType patch;
        name inlet;
        operation areaAverage;
        writeFields false;
        fields (p);
        log false;
    }}
}}
""",
    )
    put(
        "system/fvSchemes",
        """
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes
{
    default none;
    div(phi,U) bounded Gauss """
        + (
            "limitedLinearV 1"
            if order == 2
            else ("upwind" if order == 1 else "linearUpwind grad(U)")
        )
        + """;
    div(phi,k) bounded Gauss upwind;
    div(phi,omega) bounded Gauss upwind;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear limited 0.65; }
interpolationSchemes { default linear; }
snGradSchemes { default limited 0.65; }
wallDist { method meshWave; }
""",
    )
    put(
        "system/fvSolution",
        """
solvers
{
    p
    {
        solver GAMG;
        tolerance 1e-9;
        relTol 0.015;
        smoother GaussSeidel;
        nCellsInCoarsestLevel 30;
        cacheAgglomeration true;
    }
    "(U|k|omega)"
    {
        solver smoothSolver;
        smoother symGaussSeidel;
        tolerance 1e-9;
        relTol 0.1;
        nSweeps 2;
    }
}
SIMPLE { nNonOrthogonalCorrectors 0; }
relaxationFactors
{
    fields { p 0.12; }
    equations { U 0.28; k 0.5; omega 0.5; }
}
""",
    )
    put(
        "constant/MRFProperties",
        """
fan
{
    cellZone spinning;
    active yes;
    nonRotatingPatches (stationary core inlet outlet);
    origin (0 0 0);
    axis (0 0 1);
    omega """
        + str(rpm * np.pi / 30)
        + """;
}
""",
    )
    put("constant/transportProperties", "transportModel Newtonian;\nnu 1.51e-5;\n")
    put(
        "constant/turbulenceProperties",
        "simulationType laminar;\n"
        if laminar
        else "simulationType RAS;\nRAS {RASModel kOmegaSST; turbulence on; printCoeffs on;}\n",
    )
    for key, dim, iv, wall, entry, exit_bc in [
        (
            "p",
            "2 -2",
            "0",
            "zeroGradient",
            "zeroGradient",
            "fixedValue; value uniform 0",
        ),
        (
            "U",
            "1 -1",
            "(0 0 0)",
            "fixedValue; value uniform (0 0 0)",
            f"flowRateInletVelocity; volumetricFlowRate constant {q / 60000 / n}; value uniform (0 0 0)",
            "pressureInletOutletVelocity; value uniform (0 0 0)",
        ),
        (
            "k",
            "2 -2",
            "0.01",
            "kqRWallFunction; value uniform 0.01",
            "fixedValue; value uniform 0.01",
            "inletOutlet; inletValue uniform 0.01; value uniform 0.01",
        ),
        (
            "omega",
            "0 -1",
            "150",
            "omegaWallFunction; value uniform 150",
            "fixedValue; value uniform 150",
            "inletOutlet; inletValue uniform 150; value uniform 150",
        ),
        (
            "nut",
            "2 -1",
            "0",
            "nutUSpaldingWallFunction; value uniform 0",
            "calculated; value uniform 0",
            "calculated; value uniform 0",
        ),
    ]:
        if laminar and key not in ("U", "p"):
            continue
        core = "slip" if key == "U" else "zeroGradient"
        put(
            "0/" + key,
            f"""
dimensions [0 {dim} 0 0 0 0];
internalField uniform {iv};
boundaryField
{{
    rotor {{ type {wall}; }}
    stationary {{ type {wall}; }}
    core {{ type {core}; }}
    inlet {{ type {entry}; }}
    outlet {{ type {exit_bc}; }}
    sideA {{ type cyclic; }}
    sideB {{ type cyclic; }}
}}
""",
            "volVectorField" if key == "U" else "volScalarField",
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("case", type=Path)
    for k, x in {
        "n": 12,
        "R": 16.30,
        "lean": 25.0,
        "root": 5.6,
        "shroud": 0.0,
        "gap": 0.3,
        "roof": 2.55,
        "t": 0.70,
        "scale": 0.92,
        "floor": 1.2,
        "outer": 23.0,
        "rpm": 12000,
        "q": 4.0,
        "steps": 800,
        "order": 1,
    }.items():
        ap.add_argument("--" + k, type=type(x), default=x)
    ap.add_argument("--profile", action="store_true")
    ap.add_argument("--laminar", action="store_true")
    a = vars(ap.parse_args())
    a["case"].mkdir(parents=True)
    mesh(**a)
    setup(**a)
    (a["case"] / "conditions.json").write_text(json.dumps(a, default=str, indent=2))
