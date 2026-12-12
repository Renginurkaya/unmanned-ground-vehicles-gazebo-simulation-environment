"""Parkur dünyasını üretir: temel dünyaya (ika_world.sdf) bariyerleri, engelleri, eğimleri, tabelaları ve hedefi ekler.

Kullanım:  python3 parkour_generator.py <parkour_params.yaml> <temel_dunya.sdf> <cikti.sdf>
Normalde elle çalıştırılmaz; sim.launch.py her açılışta kendisi çalıştırır.

Parkurun şekli (şartname Şekil 1), araç (0,0) noktasında +x yönüne bakarak başlar:

    başlangıç ──── düzlük 1 ────┐
                                │ sağa U dönüşü
         ┌───── düzlük 2 ───────┘    (koniler, kayar engel bu düzlükte)
         │ sola U dönüşü
         └───── düzlük 3 ──────── bitiş
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import yaml

import yuzey_araclari as ya

RED = '0.8 0.05 0.05 1'
WHITE = '0.95 0.95 0.95 1'
ORANGE = '1.0 0.4 0.0 1'
DARK = '0.08 0.08 0.08 1'
# Virajda çarpışma kutusu boyu (m). Bu bir parkur ölçüsü değil, hız/doğruluk ayarıdır.
CURVE_COLLISION_STEP = 1.0
FLAT_EPS = 1e-4           # bundan az yükselen zemin düz sayılır (m)
SLAB_S_STEP = 0.125       # yan eğim yüzeyinin geçiş bölgesinde üçgen boyu (m): küçük = pürüzsüz, çok üçgen
SLAB_O_STEP = 0.25        # yan eğim yüzeyinin yol genişliği boyunca üçgen boyu (m)
SECOND_STRAIGHT = 2       # road_pieces listesinde 2. düzlüğün sırası
STRAIGHTS = {1: 0, 2: 2, 3: 4}   # düzlük numarası -> road_pieces listesindeki sırası
# Tabela/hedef görselleri (scripts/gorsel_uret.py üretir).
MEDIA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'media')


def road_pieces(road):
    """Yolun orta çizgisi: sırayla düzlük ve yay parçaları."""
    length = road['straight_length']
    radius = road['turn_radius']
    x0 = -road['start_margin']
    x1 = x0 + length
    return [
        # ('line', başlangıç x, başlangıç y, yön açısı, uzunluk)
        ('line', x0, 0.0, 0.0, length),
        # ('arc', merkez x, merkez y, başlangıç açısı, dönülen açı: eksi = sağa, artı = sola)
        ('arc', x1, -radius, math.pi / 2, -math.pi),
        ('line', x1, -2 * radius, math.pi, length),
        ('arc', x0, -3 * radius, math.pi / 2, math.pi),
        ('line', x0, -4 * radius, 0.0, length),
    ]


def on_straight(piece, s, offset):
    """Düzlük üzerinde (s, offset) noktasının dünya koordinatı ve yolun yönü."""
    _, x, y, heading, _ = piece
    return (x + math.cos(heading) * s - math.sin(heading) * offset,
            y + math.sin(heading) * s + math.cos(heading) * offset,
            heading)


def barrier_pieces(road, obstacle):
    """Bariyerin izleyeceği parçalar: yol parçaları, ama kayar engelin olduğu yerde bir aralıkla."""
    pieces = road_pieces(road)
    line = pieces[SECOND_STRAIGHT]
    _, _, _, heading, length = line
    before = obstacle['s'] - obstacle['barrier_gap'] / 2
    after = obstacle['s'] + obstacle['barrier_gap'] / 2
    x, y, _ = on_straight(line, after, 0.0)
    pieces[SECOND_STRAIGHT:SECOND_STRAIGHT + 1] = [
        ('line', line[1], line[2], heading, before),
        ('line', x, y, heading, length - after),
    ]
    return pieces


def lane_start(params, lane):
    """Düzlüğün (1, 2, 3) başlangıç noktası ve yönü: engellerin yerel çerçevesi buradan başlar."""
    return on_straight(road_pieces(params['road'])[STRAIGHTS[lane]], 0.0, 0.0)


def slope_tilt(cfg, s):
    """Yan eğimli yüzeyin s noktasındaki yatışı (eğim oranı): girişte 0'dan çıkar, ortada sabit, çıkışta iner."""
    start, approach, hold, grade = cfg['s_start'], cfg['approach'], cfg['hold'], cfg['grade']
    end = start + 2 * approach + hold
    if s <= start or s >= end:
        return 0.0
    if s < start + approach:
        return grade * (s - start) / approach
    if s <= start + approach + hold:
        return grade
    return grade * (end - s) / approach


def slope_kinks(cfg):
    start, approach, hold = cfg['s_start'], cfg['approach'], cfg['hold']
    return [start, start + approach, start + approach + hold, start + 2 * approach + hold]


def steep_points(cfg):
    """%45 rampa-platform-rampa yapısının dönüm noktaları (s): çıkış başı, platform başı, platform sonu, iniş sonu."""
    run = cfg['platform_height'] / cfg['grade']
    s0 = cfg['s_start']
    s1 = s0 + run
    s2 = s1 + cfg['platform_length']
    return s0, s1, s2, s2 + run


def steep_height(cfg, s):
    s0, s1, s2, s3 = steep_points(cfg)
    height = cfg['platform_height']
    if s <= s0 or s >= s3:
        return 0.0
    if s < s1:
        return height * (s - s0) / (s1 - s0)
    if s <= s2:
        return height
    return height * (s3 - s) / (s3 - s2)


def make_edge_profile(params):
    """Bariyer çizgisinin altındaki zemin (yükseltilmiş yüzeyin kenarı) ne kadar yüksek? Bariyer bu kenarı izler.

    Dönen işlev: edge(parça, taraf, nokta_a, nokta_b) -> [(uzaklık, yükseklik), ...] ya da None (zemin düz).
    taraf: +1 sol, -1 sağ. uzaklık: a noktasından b noktasına doğru metre. Listede uçlar ve aradaki
    dönüm noktaları var; iki nokta arasında yükseklik doğrusal değişir (yani kenar çizgisi tam izlenir)."""
    road = params['road']
    radius = road['turn_radius']
    pieces = road_pieces(road)
    slope, steep = params['side_slope'], params['steep_slope']
    high = 1 if slope['high_side'] == 'left' else -1

    def lane_s(lane, px, py):
        _, x0, y0, heading, _ = pieces[STRAIGHTS[lane]]
        return (px - x0) * math.cos(heading) + (py - y0) * math.sin(heading)

    def height(lane, side, s):
        z = 0.0
        if lane == slope['straight'] and side == high:
            z = max(z, slope_tilt(slope, s) * road['width'])
        if lane == steep['straight']:
            z = max(z, steep_height(steep, s))
        return z

    def kinks(lane):
        out = []
        if lane == slope['straight']:
            out += slope_kinks(slope)
        if lane == steep['straight']:
            out += list(steep_points(steep))
        return out

    def edge(piece, side, p_a, p_b):
        if piece[0] != 'line':
            return None
        lane = round(-piece[2] / (2 * radius)) + 1
        sa, sb = lane_s(lane, *p_a), lane_s(lane, *p_b)
        if sb - sa < 1e-6:
            return None
        inner = [k for k in kinks(lane) if sa + 1e-6 < k < sb - 1e-6]
        points = [(s - sa, height(lane, side, s)) for s in [sa] + inner + [sb]]
        if max(z for _, z in points) < FLAT_EPS:        # 0.1 mm'den az: düz say (kayan nokta gürültüsü)
            return None
        return points

    return edge


def barrier_points(piece, radius, offset, step):
    """Bir yol parçasının yanındaki bariyer çizgisini noktalara böler.

    offset: orta çizgiden uzaklık; artı = gidiş yönünün solu, eksi = sağı.
    """
    if piece[0] == 'line':
        length = piece[4]
        count = math.ceil(length / step)
        return [on_straight(piece, length * i / count, offset)[:2] for i in range(count + 1)]
    _, cx, cy, start, sweep = piece
    # Virajda iki bariyerin yarıçapı farklıdır: iç bariyer kısa, dış bariyer uzun yay çizer.
    r = radius - math.copysign(1.0, sweep) * offset
    count = math.ceil(abs(sweep) * r / step)
    return [(cx + r * math.cos(start + sweep * i / count),
             cy + r * math.sin(start + sweep * i / count))
            for i in range(count + 1)]


# ---------- SDF parçaları için küçük yardımcılar ----------

def add_shape(link, kind, pose, shape, colour=None, **size):
    """Bir link'e görüntü ('visual') ya da çarpışma ('collision') şekli ekler.

    shape: 'box' (size='x y z') ya da 'cylinder' (radius=..., length=...).
    """
    element = ET.SubElement(link, kind, name=f'{kind}_{len(link)}')
    ET.SubElement(element, 'pose').text = pose
    geometry = ET.SubElement(ET.SubElement(element, 'geometry'), shape)
    for key, value in size.items():
        ET.SubElement(geometry, key).text = str(value)
    if colour and kind == 'visual':
        material = ET.SubElement(element, 'material')
        ET.SubElement(material, 'ambient').text = colour
        ET.SubElement(material, 'diffuse').text = colour


def add_inertial(link, mass, x, y, z, height=0.0):
    """Dolu kutu varsayımıyla kütle ve atalet (x, y, z: kutu ölçüleri; height: kütle merkezi yüksekliği)."""
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'pose').text = f'0 0 {height} 0 0 0'
    ET.SubElement(inertial, 'mass').text = str(mass)
    inertia = ET.SubElement(inertial, 'inertia')
    for key, value in (('ixx', y * y + z * z), ('iyy', x * x + z * z), ('izz', x * x + y * y)):
        ET.SubElement(inertia, key).text = f'{mass / 12 * value:.5f}'


# ---------- Parkur nesneleri ----------

def sloped_stripe(profile, a, b, thickness, height):
    """Zemin eğimini izleyen bariyer parçasının üçgenleri (dünya koordinatında).

    profile: make_edge_profile çıktısı. Parça a noktasından b noktasına uzanır; altı zeminin kenarını,
    üstü ondan `height` yukarıdaki çizgiyi izler. Kenarın her doğrusal bölümü ayrı bir paralelkenar prizmadır
    (iki dikey yüz, alt ve üst kenar eğimli): basamak değil, kesintisiz eğimli bir şerit çıkar."""
    (ax, ay), (bx, by) = a, b
    yaw = math.atan2(by - ay, bx - ax)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    triangles = []
    for (x0, z0), (x1, z1) in zip(profile, profile[1:]):
        shape = ya.prism([(x0, z0), (x1, z1), (x1, z1 + height), (x0, z0 + height)], -thickness / 2, thickness / 2)
        for tri in shape:
            triangles.append(tuple((ax + cos_yaw * x - sin_yaw * o, ay + sin_yaw * x + cos_yaw * o, z)
                                   for x, o, z in tri))
    return triangles


def barrier_model(params, outdir):
    """Bütün bariyer parçalarını tek bir sabit (static) model olarak SDF'e çevirir.

    Düz zeminde bariyer kutulardan, yükseltilmiş zeminde (yan eğim, rampa, platform) eğimli OBJ
    parçalarından oluşur; OBJ dosyaları outdir içine yazılır."""
    road, barrier = params['road'], params['barrier']
    height, thickness = barrier['height'], barrier['thickness']
    # Bariyerin İÇ yüzü orta çizgiden width/2 uzakta olsun diye merkezini yarım kalınlık dışarı alıyoruz.
    side_offset = road['width'] / 2 + thickness / 2

    model = ET.Element('model', name='parkur_bariyer')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='link')

    edge = make_edge_profile(params)
    sloped = {'kirmizi': [], 'beyaz': []}      # eğimli parçaların üçgenleri, renge göre

    def add_box(kind, points_pair, colour=None):
        """İki nokta arasına düz bariyer kutusu."""
        (ax, ay), (bx, by) = points_pair
        yaw = math.atan2(by - ay, bx - ax)
        # Virajda komşu kutular arasında aralık kalmasın diye 2 cm bindirme.
        add_shape(link, kind,
                  f'{(ax + bx) / 2:.4f} {(ay + by) / 2:.4f} {height / 2:.4f} 0 0 {yaw:.5f}', 'box', colour,
                  size=f'{math.hypot(bx - ax, by - ay) + 0.02:.4f} {thickness} {height:.4f}')

    pieces = barrier_pieces(road, params['sliding_obstacle'])
    collision_triangles = []
    for offset in (side_offset, -side_offset):        # sol bariyer, sağ bariyer
        side = 1 if offset > 0 else -1
        stripe = 0
        for piece in pieces:
            # GÖRÜNTÜ: kısa kırmızı-beyaz parçalar (kamera ve LiDAR bunu görür).
            points = barrier_points(piece, road['turn_radius'], offset, barrier['stripe_length'])
            stripes = list(zip(points, points[1:]))
            shapes = []                               # düz parça için None, eğimli için üçgen listesi
            for pair in stripes:
                profile = edge(piece, side, *pair)
                name, colour = ('kirmizi', RED) if stripe % 2 == 0 else ('beyaz', WHITE)
                if profile is None:
                    add_box('visual', pair, colour)
                    shapes.append(None)
                else:
                    shapes.append(sloped_stripe(profile, *pair, thickness, height))
                    sloped[name] += shapes[-1]
                stripe += 1
            # ÇARPIŞMA: fizik motorunu yormamak için az sayıda uzun kutu
            # (her parçaya ayrı kutu konunca simülasyon belirgin yavaşlıyordu).
            if piece[0] == 'line':
                group = []            # düz ardışık parçalar tek uzun kutuda birleşir
                for pair, shape in zip(stripes, shapes):
                    if shape is None:
                        group.append(pair)
                        continue
                    if group:
                        add_box('collision', (group[0][0], group[-1][1]))
                        group = []
                    collision_triangles += shape
                if group:
                    add_box('collision', (group[0][0], group[-1][1]))
            else:
                points = barrier_points(piece, road['turn_radius'], offset, CURVE_COLLISION_STEP)
                for pair in zip(points, points[1:]):
                    add_box('collision', pair)
    for name, colour in (('kirmizi', RED), ('beyaz', WHITE)):
        if sloped[name]:
            path = os.path.join(outdir, f'bariyer_egimli_{name}.obj')
            ya.write_obj(path, sloped[name])
            add_mesh(link, 'visual', path, colour=colour)
    if collision_triangles:
        path = os.path.join(outdir, 'bariyer_egimli_carpisma.obj')
        ya.write_obj(path, collision_triangles)
        add_mesh(link, 'collision', path)
    return model


def cone_model(name, x, y, yaw, cone):
    """Tek bir trafik konisi: kare taban + üst üste üç silindir (turuncu, beyaz, turuncu)."""
    base, height, mass = cone['base'], cone['height'], cone['mass']
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} 0 0 0 {yaw:.5f}'
    link = ET.SubElement(model, 'link', name='link')
    # Kütle merkezi alçakta: gerçek konilerde ağırlık tabandadır.
    add_inertial(link, mass, base, base, 0.2, height=0.08)
    plate = 0.04
    for kind in ('collision', 'visual'):
        add_shape(link, kind, f'0 0 {plate / 2} 0 0 0', 'box', DARK, size=f'{base} {base} {plate}')
    part = (height - plate) / 3
    for i, (radius, colour) in enumerate(((0.13, ORANGE), (0.095, WHITE), (0.055, ORANGE))):
        add_shape(link, 'visual', f'0 0 {plate + part * (i + 0.5):.4f} 0 0 0', 'cylinder', colour,
                  radius=radius, length=f'{part:.4f}')
    # Çarpışma için gövde tek silindir: üç ayrı şekil simülasyonu gereksiz yavaşlatıyordu.
    add_shape(link, 'collision', f'0 0 {(height + plate) / 2:.4f} 0 0 0', 'cylinder',
              radius=0.11, length=f'{height - plate:.4f}')
    return model


def sliding_obstacle_model(x, y, heading, cfg):
    """Kayar engel: sabit köprü (direkler + ray) ve yol boyunca değil, yola DİK kayan pano.

    Panoyu kayar eklem (prismatic) taşır; hedef konumu scripts/kayar_engel.py yayınlar.
    """
    width, thickness = cfg['width'], cfg['thickness']
    bottom, top = cfg['bottom'], cfg['top']
    post = cfg['travel'] + width / 2 + 0.2      # direkler panonun en uç konumunun da dışında
    rail_z = top + 0.2

    model = ET.Element('model', name='kayar_engel')
    ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} 0 0 0 {heading:.5f}'

    frame = ET.SubElement(model, 'link', name='kopru')
    add_inertial(frame, 20.0, 0.2, 2 * post, 0.2, height=rail_z)
    for kind in ('collision', 'visual'):
        for side in (post, -post):
            add_shape(frame, kind, f'0 {side} {rail_z / 2} 0 0 0', 'box', DARK, size=f'0.08 0.08 {rail_z}')
        add_shape(frame, kind, f'0 0 {rail_z} 0 0 0', 'box', DARK, size=f'0.08 {2 * post} 0.08')
    world_joint = ET.SubElement(model, 'joint', name='kopru_sabit', type='fixed')
    ET.SubElement(world_joint, 'parent').text = 'world'
    ET.SubElement(world_joint, 'child').text = 'kopru'

    panel = ET.SubElement(model, 'link', name='pano')
    ET.SubElement(panel, 'pose').text = f'0 0 {(bottom + top) / 2} 0 0 0'
    ET.SubElement(panel, 'gravity').text = 'false'
    add_inertial(panel, 5.0, thickness, width, top - bottom)
    for kind in ('collision', 'visual'):
        add_shape(panel, kind, '0 0 0 0 0 0', 'box', DARK, size=f'{thickness} {width} {top - bottom}')

    slide = ET.SubElement(model, 'joint', name='pano_eklemi', type='prismatic')
    ET.SubElement(slide, 'parent').text = 'kopru'
    ET.SubElement(slide, 'child').text = 'pano'
    axis = ET.SubElement(slide, 'axis')
    ET.SubElement(axis, 'xyz').text = '0 1 0'            # modelin y ekseni = yola dik
    limit = ET.SubElement(axis, 'limit')
    ET.SubElement(limit, 'lower').text = str(-cfg['travel'] - 0.05)
    ET.SubElement(limit, 'upper').text = str(cfg['travel'] + 0.05)
    # Gazebo, hız komutlu eklemde konum sınırlarını ancak kuvvet (effort) sınırı da yazılırsa uygular.
    ET.SubElement(limit, 'effort').text = '1000000'

    plugin = ET.SubElement(model, 'plugin', filename='gz-sim-joint-position-controller-system',
                           name='gz::sim::systems::JointPositionController')
    for key, value in (('joint_name', 'pano_eklemi'), ('topic', '/parkur/kayar_engel/komut'),
                       ('use_velocity_commands', 'true'),
                       ('cmd_max', cfg['speed'] * 1.5), ('cmd_min', -cfg['speed'] * 1.5)):
        ET.SubElement(plugin, key).text = str(value)
    return model


def add_picture(link, pose, surface, picture, width, height):
    """Üstüne görsel kaplanmış düz bir yüzey (yalnız görüntü). surface: birim boyutlu OBJ dosyası."""
    visual = ET.SubElement(link, 'visual', name=f'visual_{len(link)}')
    ET.SubElement(visual, 'pose').text = pose
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
    ET.SubElement(mesh, 'uri').text = 'file://' + os.path.normpath(os.path.join(MEDIA, surface))
    ET.SubElement(mesh, 'scale').text = f'1 {width} {height}'
    material = ET.SubElement(visual, 'material')
    for key in ('ambient', 'diffuse'):
        ET.SubElement(material, key).text = '1 1 1 1'
    metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
    path = os.path.normpath(os.path.join(MEDIA, picture))
    ET.SubElement(metal, 'albedo_map').text = path
    ET.SubElement(metal, 'roughness').text = '1.0'
    ET.SubElement(metal, 'metalness').text = '0.0'
    # Güneşi arkasına alan tabelalar kapkara görünmesin diye görsel kendi ışığını da hafifçe yayar.
    ET.SubElement(metal, 'emissive_map').text = path


def post_model(name, x, y, heading, top):
    """Tabela ve hedefin ortak ayağı: taban ve direk. top: direğin üst ucu (m). Çarpışması yok (yol dışında)."""
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} 0 0 0 {heading:.5f}'
    link = ET.SubElement(model, 'link', name='link')
    for size in ('0.40 0.05 0.03', '0.05 0.40 0.03'):
        add_shape(link, 'visual', '0.02 0 0.015 0 0 0', 'box', DARK, size=size)
    add_shape(link, 'visual', f'0.03 0 {top / 2:.4f} 0 0 0', 'cylinder', DARK, radius=0.02, length=f'{top:.4f}')
    return model, link


def sign_model(number, x, y, heading, cfg):
    """Aşama tabelası. Modelin +x'i yolun yönü; yüzü -x'e, yani yaklaşan araca bakar."""
    diameter, z = cfg['outer_diameter'], cfg['center_height']
    model, link = post_model(f'tabela_{number}', x, y, heading, z - diameter / 2)
    add_picture(link, f'0 0 {z} 0 0 0', 'daire.obj', f'tabela_{number}.png', diameter, diameter)
    # Arkadan bakınca da bir şey görünsün diye gri arka yüz.
    add_shape(link, 'visual', f'0.008 0 {z} 0 {math.pi / 2:.5f} 0', 'cylinder', '0.4 0.4 0.4 1',
              radius=diameter / 2, length=0.006)
    return model


def target_model(x, y, heading, cfg):
    """Atış hedefi: çerçeveye oturtulmuş A3 kâğıt (şartname 6.10)."""
    width, height, z = cfg['width'], cfg['height'], cfg['center_height']
    rim = 0.03
    model, link = post_model('atis_hedefi', x, y, heading, z - height / 2 - rim)
    add_picture(link, f'0 0 {z} 0 0 0', 'dikdortgen.obj', 'hedef.png', width, height)
    for dz in (-(height + rim) / 2, (height + rim) / 2):
        add_shape(link, 'visual', f'0.006 0 {z + dz:.4f} 0 0 0', 'box', DARK, size=f'0.02 {width + 2 * rim} {rim}')
    for dy in (-(width + rim) / 2, (width + rim) / 2):
        add_shape(link, 'visual', f'0.006 {dy:.4f} {z} 0 0 0', 'box', DARK, size=f'0.02 {rim} {height}')
    add_shape(link, 'visual', f'0.015 0 {z} 0 0 0', 'box', '0.4 0.4 0.4 1', size=f'0.008 {width} {height}')
    return model


# ---------- 6.4: eğimler ve yükseltilmiş engeller (3B yüzey dosyalarından) ----------

GREY = '0.60 0.60 0.60 1'
DARK_GREY = '0.42 0.42 0.45 1'
BLACK = '0.07 0.07 0.07 1'


def add_mesh(link, kind, obj_path, pose='0 0 0 0 0 0', colour=None, picture=None):
    """Bir OBJ şeklini görüntü ya da çarpışma olarak ekler. picture verilirse yüzeye kaplanır."""
    element = ET.SubElement(link, kind, name=f'{kind}_{len(link)}')
    ET.SubElement(element, 'pose').text = pose
    mesh = ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh')
    ET.SubElement(mesh, 'uri').text = 'file://' + obj_path
    if kind != 'visual':
        return
    material = ET.SubElement(element, 'material')
    if picture:
        ET.SubElement(element, 'cast_shadows').text = 'false'
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = '1 1 1 1'
        metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
        ET.SubElement(metal, 'albedo_map').text = picture
        ET.SubElement(metal, 'roughness').text = '0.9'
        ET.SubElement(metal, 'metalness').text = '0.0'
    else:
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = colour or GREY


def lane_model(name, params, lane):
    """Düzlüğün başına oturan sabit model: içindeki şekiller o düzlüğün (s, offset) çerçevesinde verilir."""
    x, y, heading = lane_start(params, lane)
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} 0 0 0 {heading:.5f}'
    return model, ET.SubElement(model, 'link', name='link')


def side_slope_model(params, outdir):
    cfg, half = params['side_slope'], params['road']['width'] / 2
    high = 1.0 if cfg['high_side'] == 'left' else -1.0
    start, approach, hold = cfg['s_start'], cfg['approach'], cfg['hold']
    # Geçiş bölgelerinde (yatış 0'dan %20'ye çıkarken) yüzey burulmuş bir yüzeydir: sık üçgenlenmezse iri
    # üçgenlerin kırık çizgileri ışın gibi görünür. Sabit bölümde yüzey düz bir düzlemdir: tek dilim yeter.
    # Dönüm noktaları (start, ...) ızgarada TAM durur: bariyer kenarı bunlara göre çizilir.
    s_values = []
    for a, b, step in ((start, start + approach, SLAB_S_STEP),
                       (start + approach, start + approach + hold, hold),
                       (start + approach + hold, start + 2 * approach + hold, SLAB_S_STEP)):
        n = max(1, math.ceil((b - a) / step - 1e-9))
        s_values += [a + (b - a) * i / n for i in range(n)]
    s_values.append(start + 2 * approach + hold)
    # Yatış yol genişliği boyunca doğrusal: alçak kenarda 0, yüksek kenarda eğim x genişlik.
    # Bariyerin altına doğru 10 cm taşar (kenarda boşluk kalmasın).
    n_o = max(1, math.ceil(2 * half / SLAB_O_STEP - 1e-9))
    o_values = [-half - 0.1] + [-half + 2 * half * i / n_o for i in range(n_o + 1)] + [half + 0.1]
    z_func = lambda s, o: slope_tilt(cfg, s) * min(max(high * o + half, 0.0), 2 * half)
    path = os.path.join(outdir, 'yan_egim.obj')
    ya.write_obj(path, ya.heightfield_solid(s_values, o_values, z_func))
    model, link = lane_model('yan_egim', params, cfg['straight'])
    for kind in ('collision', 'visual'):
        add_mesh(link, kind, path, colour=GREY)
    return model


def block_model(params, outdir):
    cfg, half = params['block'], params['road']['width'] / 2
    s0, s1, height = cfg['s'], cfg['s'] + cfg['length'], cfg['height']
    path = os.path.join(outdir, 'dik_engel.obj')
    ya.write_obj(path, ya.prism([(s0, 0.0), (s1, 0.0), (s1, height), (s0, height)], -half, half))
    model, link = lane_model('dik_engel', params, cfg['straight'])
    for kind in ('collision', 'visual'):
        add_mesh(link, kind, path, colour=GREY)
    return model


def bumps_model(params, outdir):
    cfg, half = params['bumps'], params['road']['width'] / 2
    base, top, height = cfg['base'], cfg['top'], cfg['height']
    profile = [(-base / 2, 0.0), (base / 2, 0.0), (top / 2, height), (-top / 2, height)]    # yamuk kesit
    ranges = {'left': (0.0, half + 0.1), 'right': (-half - 0.1, 0.0), 'full': (-half - 0.1, half + 0.1)}
    model, link = lane_model('tumsekler', params, cfg['straight'])
    for side in sorted({side for _, side in cfg['positions']}):
        ya.write_obj(os.path.join(outdir, f'tumsek_{side}.obj'), ya.prism(profile, *ranges[side]))
    for s, side in cfg['positions']:
        for kind in ('collision', 'visual'):
            add_mesh(link, kind, os.path.join(outdir, f'tumsek_{side}.obj'), pose=f'{s} 0 0 0 0 0', colour=BLACK)
    return model


def steep_slope_model(params, outdir):
    cfg, half = params['steep_slope'], params['road']['width'] / 2
    s0, s1, s2, s3 = steep_points(cfg)
    height = cfg['platform_height']
    path = os.path.join(outdir, 'rampa_platform.obj')
    ya.write_obj(path, ya.prism([(s0, 0.0), (s3, 0.0), (s2, height), (s1, height)], -half - 0.1, half + 0.1))
    model, link = lane_model('rampa_platform', params, cfg['straight'])
    for kind in ('collision', 'visual'):
        add_mesh(link, kind, path, colour=DARK_GREY)
    return model


def stop_marks_model(params, outdir):
    """Rampaların üzerindeki "STOP" işaretleri (yalnız görüntü): rampanın yüzeyine yatan, görsel kaplı dörtgenler."""
    cfg, half = params['steep_slope'], params['road']['width'] / 2
    s0, s1, s2, s3 = steep_points(cfg)
    theta = math.atan(cfg['grade'])
    reach = cfg['stop_mark_depth'] / 2 * math.cos(theta)         # işaretin yarım boyunun yatay izdüşümü
    picture = os.path.normpath(os.path.join(MEDIA, 'stop.png'))
    model, link = lane_model('stop_isaretleri', params, cfg['straight'])
    for name, start, end in (('stop_cikis', s0, s1), ('stop_inis', s2, s3)):
        centre = start + cfg['stop_mark_at'] * (end - start)
        sa, sb = centre - reach, centre + reach
        lift = 0.004                                             # zeminle çakışıp titremesin diye 4 mm yukarıda
        a = (sa, half, steep_height(cfg, sa) + lift)
        b = (sb, half, steep_height(cfg, sb) + lift)
        c = (sb, -half, steep_height(cfg, sb) + lift)
        d = (sa, -half, steep_height(cfg, sa) + lift)
        # Yaklaşan aracın bakışında: sağ = -offset (u artar), uzak = +s (v artar).
        triangles, uvs = ya.textured_quad(a, b, c, d, (0, 0), (0, 1), (1, 1), (1, 0))
        path = os.path.join(outdir, f'{name}.obj')
        ya.write_obj(path, triangles, uvs)
        add_mesh(link, 'visual', path, picture=picture)
    return model


def obstacle_models(params, outdir):
    return [side_slope_model(params, outdir), block_model(params, outdir), bumps_model(params, outdir),
            steep_slope_model(params, outdir), stop_marks_model(params, outdir)]


def build_world(params_file, base_world, out_file):
    with open(params_file) as f:
        params = yaml.safe_load(f)
    tree = ET.parse(base_world)
    world = tree.getroot().find('world')
    # Boş test dünyasındaki deneme bloğu parkurda olmamalı.
    for model in world.findall('model'):
        if model.get('name') == 'test_obstacle':
            world.remove(model)
    outdir = os.path.dirname(os.path.abspath(out_file))
    world.append(barrier_model(params, outdir))
    for model in obstacle_models(params, outdir):
        world.append(model)

    second = road_pieces(params['road'])[SECOND_STRAIGHT]
    for number, (s, offset) in enumerate(params['cones']['positions'], start=1):
        x, y, heading = on_straight(second, s, offset)
        world.append(cone_model(f'koni_{number}', x, y, heading, params['cones']))
    x, y, heading = on_straight(second, params['sliding_obstacle']['s'], 0.0)
    world.append(sliding_obstacle_model(x, y, heading, params['sliding_obstacle']))

    pieces = road_pieces(params['road'])
    signs = params['signs']
    for number, straight, s in signs['list']:
        x, y, heading = on_straight(pieces[STRAIGHTS[straight]], s, -signs['side_offset'])   # eksi = sağ
        world.append(sign_model(number, x, y, heading, signs))
    x, y, heading = on_straight(pieces[STRAIGHTS[3]], params['target']['s'], 0.0)
    world.append(target_model(x, y, heading, params['target']))
    tree.write(out_file, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    build_world(sys.argv[1], sys.argv[2], sys.argv[3])
