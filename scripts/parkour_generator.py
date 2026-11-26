"""Parkur dünyasını üretir: temel dünyaya (ika_world.sdf) yol bariyerlerini ekler.

Kullanım:  python3 parkour_generator.py <parkour_params.yaml> <temel_dunya.sdf> <cikti.sdf>
Normalde elle çalıştırılmaz; sim.launch.py her açılışta kendisi çalıştırır.

Parkurun şekli (şartname Şekil 1), araç (0,0) noktasında +x yönüne bakarak başlar:

    başlangıç ──── düzlük 1 ────┐
                                │ sağa U dönüşü
         ┌───── düzlük 2 ───────┘
         │ sola U dönüşü
         └───── düzlük 3 ──────── bitiş
"""
import math
import sys
import xml.etree.ElementTree as ET

import yaml

RED = '0.8 0.05 0.05 1'
WHITE = '0.95 0.95 0.95 1'
# Virajda çarpışma kutusu boyu (m). Bu bir parkur ölçüsü değil, hız/doğruluk ayarıdır.
CURVE_COLLISION_STEP = 1.0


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


def barrier_points(piece, radius, offset, step):
    """Bir yol parçasının yanındaki bariyer çizgisini noktalara böler.

    offset: orta çizgiden uzaklık; artı = gidiş yönünün solu, eksi = sağı.
    """
    if piece[0] == 'line':
        _, x, y, heading, length = piece
        count = math.ceil(length / step)
        return [(x + math.cos(heading) * length * i / count - math.sin(heading) * offset,
                 y + math.sin(heading) * length * i / count + math.cos(heading) * offset)
                for i in range(count + 1)]
    _, cx, cy, start, sweep = piece
    # Virajda iki bariyerin yarıçapı farklıdır: iç bariyer kısa, dış bariyer uzun yay çizer.
    r = radius - math.copysign(1.0, sweep) * offset
    count = math.ceil(abs(sweep) * r / step)
    return [(cx + r * math.cos(start + sweep * i / count),
             cy + r * math.sin(start + sweep * i / count))
            for i in range(count + 1)]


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
        """İki nokta arasına bir bariyer kutusu koyar. kind: 'visual' (görüntü) ya da 'collision' (çarpışma)."""
        (ax, ay), (bx, by) = points_pair
        element = ET.SubElement(link, kind, name=f'{kind}_{len(link)}')
        yaw = math.atan2(by - ay, bx - ax)
        ET.SubElement(element, 'pose').text = (
            f'{(ax + bx) / 2:.4f} {(ay + by) / 2:.4f} {height / 2} 0 0 {yaw:.5f}')
        box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
        # Virajda komşu kutular arasında aralık kalmasın diye 2 cm bindirme.
        ET.SubElement(box, 'size').text = (
            f'{math.hypot(bx - ax, by - ay) + 0.02:.4f} {thickness} {height}')
        if colour:
            material = ET.SubElement(element, 'material')
            ET.SubElement(material, 'ambient').text = colour
            ET.SubElement(material, 'diffuse').text = colour

    for offset in (side_offset, -side_offset):        # sol bariyer, sağ bariyer
        stripe = 0
        for piece in road_pieces(road):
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
    tree.write(out_file, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    build_world(sys.argv[1], sys.argv[2], sys.argv[3])
