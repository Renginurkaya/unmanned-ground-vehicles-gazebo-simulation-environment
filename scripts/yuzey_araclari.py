"""Parkur engelleri (rampa, blok, tümsek, yan eğim, işaret) için basit 3B yüzey (OBJ) üreticileri.

Koordinatlar bir düzlüğün YEREL çerçevesindedir (parkour_generator.py modeli düzlüğün başına koyar):
    x = düzlük boyunca ilerleme (s), y = yolun solu (offset), z = yukarı.

OBJ: 3B şekil dosyası. Köşe noktaları ve üçgenlerden oluşan düz metin. Gazebo hem görüntü hem çarpışma
için bu dosyaları okuyabilir.
"""


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _normal(tri):
    return _cross(_sub(tri[1], tri[0]), _sub(tri[2], tri[0]))


def write_obj(path, triangles, uv_triangles=None):
    """Üçgen listesini OBJ olarak yazar. Her üçgenin kendi köşeleri ve düz (tek) yüzey normali vardır.

    triangles: [((x, y, z), (x, y, z), (x, y, z)), ...]
    uv_triangles: aynı sırada [((u, v), (u, v), (u, v)), ...] (görsel kaplanacaksa)
    """
    lines, count = [], 0
    for index, tri in enumerate(triangles):
        n = _normal(tri)
        length = (_dot(n, n)) ** 0.5
        if length < 1e-9:                 # alanı sıfır olan (bozuk) üçgeni atla
            continue
        n = (n[0] / length, n[1] / length, n[2] / length)
        for p in tri:
            lines.append(f'v {p[0]:.5f} {p[1]:.5f} {p[2]:.5f}')
        if uv_triangles:
            for uv in uv_triangles[index]:
                lines.append(f'vt {uv[0]:.5f} {uv[1]:.5f}')
        lines.append(f'vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}')
        a, b, c = count * 3 + 1, count * 3 + 2, count * 3 + 3
        nn = count + 1
        if uv_triangles:
            lines.append(f'f {a}/{a}/{nn} {b}/{b}/{nn} {c}/{c}/{nn}')
        else:
            lines.append(f'f {a}//{nn} {b}//{nn} {c}//{nn}')
        count += 1
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return count


def orient_outward(triangles):
    """Üçgenlerin yüzünü şeklin DIŞINA çevirir (şeklin ağırlık merkezine göre). Dışbükey ya da
    ağırlık merkezi içinde kalan şekiller için doğrudur."""
    points = [p for tri in triangles for p in tri]
    center = tuple(sum(p[i] for p in points) / len(points) for i in range(3))
    out = []
    for a, b, c in triangles:
        if _dot(_normal((a, b, c)), _sub(center, a)) > 0:      # içe bakıyor: ters çevir
            out.append((a, c, b))
        else:
            out.append((a, b, c))
    return out


def prism(profile, o0, o1):
    """(s, z) çokgenini (dışbükey olmalı) yanlamasına o0..o1 arasında uzatarak kapalı bir katı yapar.

    Rampa, platform, blok ve tümsek bu şekilde yapılır: profil yandan görünüşüdür."""
    k = len(profile)
    front = [(s, o0, z) for s, z in profile]
    back = [(s, o1, z) for s, z in profile]
    triangles = []
    for i in range(1, k - 1):
        triangles.append((front[0], front[i], front[i + 1]))
        triangles.append((back[0], back[i], back[i + 1]))
    for i in range(k):
        j = (i + 1) % k
        triangles.append((front[i], front[j], back[j]))
        triangles.append((front[i], back[j], back[i]))
    return orient_outward(triangles)


def heightfield_solid(s_values, o_values, z_func):
    """Üst yüzeyi z = z_func(s, o) olan, altı z=0 düzleminde biten kapalı katı (yan eğim için)."""
    top = [[(s, o, z_func(s, o)) for o in o_values] for s in s_values]
    flat = lambda p: (p[0], p[1], 0.0)
    triangles = []
    for i in range(len(s_values) - 1):
        for j in range(len(o_values) - 1):
            a, b, c, d = top[i][j], top[i + 1][j], top[i + 1][j + 1], top[i][j + 1]
            triangles += [(a, b, c), (a, c, d)]
            triangles += [(flat(a), flat(c), flat(b)), (flat(a), flat(d), flat(c))]
    walls = ([(top[0][j], top[0][j + 1]) for j in range(len(o_values) - 1)] +
             [(top[-1][j], top[-1][j + 1]) for j in range(len(o_values) - 1)] +
             [(top[i][0], top[i + 1][0]) for i in range(len(s_values) - 1)] +
             [(top[i][-1], top[i + 1][-1]) for i in range(len(s_values) - 1)])
    for p, q in walls:
        triangles += [(p, q, flat(q)), (p, flat(q), flat(p))]
    return orient_outward(triangles)


def textured_quad(a, b, c, d, uv_a, uv_b, uv_c, uv_d):
    """Dörtgen yüzey (üstü görsel kaplı işaret için). Yüzü yukarı (+z) bakacak şekilde üçgenlenir."""
    triangles = [(a, b, c), (a, c, d)]
    uvs = [(uv_a, uv_b, uv_c), (uv_a, uv_c, uv_d)]
    fixed_t, fixed_uv = [], []
    for tri, uv in zip(triangles, uvs):
        if _normal(tri)[2] < 0:
            tri, uv = (tri[0], tri[2], tri[1]), (uv[0], uv[2], uv[1])
        fixed_t.append(tri)
        fixed_uv.append(uv)
    return fixed_t, fixed_uv
