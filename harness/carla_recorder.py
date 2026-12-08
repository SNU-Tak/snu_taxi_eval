"""Parse a CARLA recorder file (version 2): actors (EventAdd) and per-frame positions (Position packets).
Positions in metres, CARLA world frame (left-handed; ROS map frame = (x, -y), yaw -> -yaw)."""
import struct, sys

def parse(path):
    b = open(path, 'rb').read()
    p = 0
    def u16(q): return struct.unpack_from('<H', b, q)[0]
    def rs(q):
        n = u16(q); return b[q + 2:q + 2 + n].decode('latin1'), q + 2 + n
    p = 2; _, p = rs(p); p += 8; _, p = rs(p)
    actors, frames, bbox = {}, [], {}
    t = None
    while p < len(b):
        pid = b[p]; sz = struct.unpack_from('<I', b, p + 1)[0]; q = p + 5; end = q + sz; p = end
        if pid == 0:
            fid, dur, t = struct.unpack_from('<Qdd', b, q)   # id, this frame's duration, elapsed [s]
        elif pid == 2:
            n = u16(q); q += 2
            for _ in range(n):
                aid, typ = struct.unpack_from('<IB', b, q); q += 5 + 24
                q += 4; bp, q = rs(q); na = u16(q); q += 2
                attrs = {}
                for _ in range(na):
                    q += 1; k, q = rs(q); v, q = rs(q); attrs[k] = v
                actors[aid] = dict(bp=bp, role=attrs.get('role_name', ''), attrs=attrs)
        elif pid == 6:
            n = u16(q); q += 2
            pos = {}
            for _ in range(n):
                aid, x, y, z, r0, r1, r2 = struct.unpack_from('<I6f', b, q); q += 28
                pos[aid] = (x / 100, y / 100, z / 100, r0, r1, r2)
            frames.append((t, pos))
        elif pid == 13:                       # bounding boxes: id, origin [cm], extent [cm]
            n = u16(q); q += 2
            for _ in range(n):
                aid, ox, oy, oz, ex, ey, ez = struct.unpack_from('<I6f', b, q); q += 28
                bbox[aid] = (2 * ex / 100, 2 * ey / 100)
    for k, v in bbox.items():
        if k in actors:
            actors[k]['size'] = v              # length, width [m]
    return actors, frames

if __name__ == '__main__':
    a, f = parse(sys.argv[1])
    for k, v in a.items(): print(k, v)
    for t, pos in f[:1] + f[-1:]:
        print(t, {k: tuple(round(c, 2) for c in v) for k, v in pos.items() if a.get(k, {}).get('bp', '').startswith('vehicle')})
