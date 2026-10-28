"""Small dependency-free geometry shared by the HTTP plane editor."""
import math

EARTH_R = 6371000.0


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def project_world(lat, lon, zoom=19):
    size = 256 * 2 ** zoom
    lat = max(-85.0511287798066, min(85.0511287798066, lat))
    return [(lon + 180) / 360 * size,
            (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * size]


def unproject_world(x, y, zoom=19):
    size = 256 * 2 ** zoom
    return [math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / size)))), x / size * 360 - 180]


def interpolate(a, b, ratio):
    ax, ay = project_world(*a); bx, by = project_world(*b)
    return unproject_world(ax + (bx - ax) * ratio, ay + (by - ay) * ratio)


def _multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def rotation(pose):
    r, p, y = map(math.radians, pose[3:6]); cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p); cy, sy = math.cos(y), math.sin(y)
    return _multiply(_multiply([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]],
                              [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]),
                     [[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def camera_projection(point, entry, distortion=None):
    """Match annotate_planes.py's ENU -> FLU -> LFD -> L2C chain."""
    if not entry or entry.get('projection_available') is False or not entry.get('intrinsics') or not entry.get('extrinsics'):
        return None
    try:
        pose, K, L = entry['pose'], entry['intrinsics'][0], entry['extrinsics'][0]
        if len(pose) != 6 or len(K) != 3 or any(len(row) != 3 for row in K): return None
        if len(L) != 4 or any(len(row) != 4 for row in L): return None
        east = math.radians(point[1] - pose[1]) * math.cos(math.radians(pose[0])) * EARTH_R
        north = math.radians(point[0] - pose[0]) * EARTH_R
        R = rotation(pose)
        flu = [R[0][j] * east + R[1][j] * north for j in range(3)]
        lfd = [flu[1], flu[0], -flu[2], 1]
        x, y, z = [sum(L[i][j] * lfd[j] for j in range(4)) for i in range(3)]
        if z <= 0: return None
        x, y = x / z, y / z
        coefficients = distortion if distortion is not None else entry.get('distortion', [])
        if len(coefficients) >= 4:
            c = list(coefficients) + [0] * max(0, 14 - len(coefficients))
            k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4 = c[:12]
            r2 = x*x + y*y; r4 = r2*r2; r6 = r4*r2
            divisor = 1 + k4*r2 + k5*r4 + k6*r6
            if abs(divisor) < 1e-14: return None
            radial = (1 + k1*r2 + k2*r4 + k3*r6) / divisor
            x, y = (x*radial + 2*p1*x*y + p2*(r2 + 2*x*x) + s1*r2 + s2*r4,
                    y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y + s3*r2 + s4*r4)
            if any(c[12:14]): return None  # Unsupported tilted-sensor models must not look calibrated.
        u, v = K[0][0] * x + K[0][2], K[1][1] * y + K[1][2]
        return [round(u), round(v)] if finite(u) and finite(v) else None
    except (KeyError, IndexError, TypeError, ValueError, ZeroDivisionError):
        return None


def camera_fov(entry, image_size, distance=800):
    """Return distortion-aware horizontal boundary rays in geographic coordinates."""
    if not entry or entry.get('projection_available') is False or not entry.get('intrinsics') or not entry.get('extrinsics'): return []
    try:
        K, L, pose = entry['intrinsics'][0], entry['extrinsics'][0], entry['pose']
        distortion = list(entry.get('distortion', [])) + [0] * 8
        k1, k2, p1, p2, k3, k4, k5, k6 = distortion[:8]
        result = []
        for u in [0, image_size[0] - 1]:
            xd, yd = (u-K[0][2])/K[0][0], 0.0
            x, y = xd, yd
            for _ in range(8):
                r2 = x*x+y*y; radial = (1+k1*r2+k2*r2*r2+k3*r2**3)/(1+k4*r2+k5*r2*r2+k6*r2**3)
                tx = 2*p1*x*y+p2*(r2+2*x*x); ty = p1*(r2+2*y*y)+2*p2*x*y
                x, y = (xd-tx)/radial, (yd-ty)/radial
            ray = [x, y, 1]
            lfd = [sum(L[i][j] * ray[i] for i in range(3)) for j in range(3)]
            flu = [lfd[1], lfd[0], -lfd[2]]
            yaw = math.radians(pose[5]); e = flu[0]*math.cos(yaw)-flu[1]*math.sin(yaw)
            n = flu[0]*math.sin(yaw)+flu[1]*math.cos(yaw); length = math.hypot(e, n)
            result.append([pose[0] + math.degrees(n/length*distance/EARTH_R),
                           pose[1] + math.degrees(e/length*distance/EARTH_R/math.cos(math.radians(pose[0])))])
        return result
    except (ValueError, TypeError, IndexError, KeyError, ZeroDivisionError):
        return []
