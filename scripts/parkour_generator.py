"""Parkur dünyasını üretir: temel dünyaya (ika_world.sdf) bariyerleri, engelleri, tabelaları ve hedefi ekler.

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

RED = '0.8 0.05 0.05 1'
WHITE = '0.95 0.95 0.95 1'
ORANGE = '1.0 0.4 0.0 1'
DARK = '0.08 0.08 0.08 1'
# Virajda çarpışma kutusu boyu (m). Bu bir parkur ölçüsü değil, hız/doğruluk ayarıdır.
CURVE_COLLISION_STEP = 1.0
SECOND_STRAIGHT = 2        # road_pieces listesinde 2. düzlüğün sırası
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

def barrier_model(params):
    """Bütün bariyer parçalarını tek bir sabit (static) model olarak SDF'e çevirir."""
    road, barrier = params['road'], params['barrier']
    height, thickness = barrier['height'], barrier['thickness']
    # Bariyerin İÇ yüzü orta çizgiden width/2 uzakta olsun diye merkezini yarım kalınlık dışarı alıyoruz.
    side_offset = road['width'] / 2 + thickness / 2

    model = ET.Element('model', name='parkur_bariyer')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='link')

    def add_box(kind, points_pair, colour=None):
        (ax, ay), (bx, by) = points_pair
        yaw = math.atan2(by - ay, bx - ax)
        # Virajda komşu kutular arasında aralık kalmasın diye 2 cm bindirme.
        add_shape(link, kind,
                  f'{(ax + bx) / 2:.4f} {(ay + by) / 2:.4f} {height / 2} 0 0 {yaw:.5f}', 'box', colour,
                  size=f'{math.hypot(bx - ax, by - ay) + 0.02:.4f} {thickness} {height}')

    pieces = barrier_pieces(road, params['sliding_obstacle'])
    for offset in (side_offset, -side_offset):        # sol bariyer, sağ bariyer
        stripe = 0
        for piece in pieces:
            # GÖRÜNTÜ: kısa kırmızı-beyaz parçalar (kamera ve LiDAR bunu görür).
            points = barrier_points(piece, road['turn_radius'], offset, barrier['stripe_length'])
            for pair in zip(points, points[1:]):
                add_box('visual', pair, RED if stripe % 2 == 0 else WHITE)
                stripe += 1
            # ÇARPIŞMA: fizik motorunu yormamak için az sayıda uzun kutu
            # (her parçaya ayrı kutu konunca simülasyon belirgin yavaşlıyordu).
            step = piece[4] if piece[0] == 'line' else CURVE_COLLISION_STEP
            points = barrier_points(piece, road['turn_radius'], offset, step)
            for pair in zip(points, points[1:]):
                add_box('collision', pair)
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


def build_world(params_file, base_world, out_file):
    with open(params_file) as f:
        params = yaml.safe_load(f)
    tree = ET.parse(base_world)
    world = tree.getroot().find('world')
    # Boş test dünyasındaki deneme bloğu parkurda olmamalı.
    for model in world.findall('model'):
        if model.get('name') == 'test_obstacle':
            world.remove(model)
    world.append(barrier_model(params))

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
