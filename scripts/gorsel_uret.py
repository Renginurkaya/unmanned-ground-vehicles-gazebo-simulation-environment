"""Aşama tabelalarının ve atış hedefinin görsellerini (PNG) ve yüzey şekillerini (OBJ) üretir.

Bir kez elle çalıştırılır, çıktılar media/ klasöründe depoda durur (herkes aynı tabelayı görsün diye):
    python3 scripts/gorsel_uret.py media [yazı_tipi.ttf]
Gerekli: python3-pil.

Yazı tipi: şartname 6.2 'Arial Black' ister; Ubuntu'da kurulu değil. Varsayılan olarak ona en çok
benzeyen kurulu tip (DejaVu Sans Bold, hafif kalınlaştırılmış) kullanılır. Arial Black dosyanız
varsa ikinci argüman olarak verin.
"""
import math
import os
import sys

from PIL import Image, ImageDraw, ImageFont

DEFAULT_FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RED, WHITE, BLACK, GREY = (255, 0, 0), (255, 255, 255), (0, 0, 0), (190, 190, 190)
# Oranlar takımın gönderdiği tabela örneğinden ölçüldü (dış çapa göre):
RING = 0.135        # kırmızı halkanın kalınlığı
DIGIT = 0.271       # rakamın yüksekliği
SCALE = 2           # kenarlar pürüzsüz olsun diye 2 kat büyük çizip küçültüyoruz


def sign_image(number, font_file):
    size = 1024 * SCALE
    # Dairenin dışı görünmez (yüzey de daire); kenarda beyaz çizgi kalmasın diye zemin kırmızı.
    image = Image.new('RGB', (size, size), RED)
    draw = ImageDraw.Draw(image)
    ring = RING * size
    draw.ellipse((ring, ring, size - ring, size - ring), fill=WHITE)
    # Rakam yüksekliği tam DIGIT olacak yazı boyutunu "8" üzerinden hesapla.
    probe = ImageFont.truetype(font_file, 1000).getbbox('8')
    font_size = int(1000 * DIGIT * size / (probe[3] - probe[1]))
    font = ImageFont.truetype(font_file, font_size)
    bold = int(0.0075 * font_size) if font_file == DEFAULT_FONT else 0
    box = draw.textbbox((0, 0), str(number), font=font, stroke_width=bold)
    draw.text(((size - box[0] - box[2]) / 2, (size - box[1] - box[3]) / 2), str(number),
              font=font, fill=BLACK, stroke_width=bold, stroke_fill=BLACK)
    return image.resize((1024, 1024), Image.LANCZOS)


def target_image():
    """Şartname Şekil 5: A3 yatay kâğıt; çapları 6, 12, 18 cm daireler; 36 x 24 cm kareli alan."""
    px = 40 * SCALE                           # 1 cm kaç piksel
    width, height = 42 * px, int(29.7 * px)
    image = Image.new('RGB', (width, height), WHITE)
    draw = ImageDraw.Draw(image)
    cx, cy = width / 2, height / 2
    for i in range(-18, 19):
        draw.line((cx + i * px, cy - 12 * px, cx + i * px, cy + 12 * px), fill=GREY, width=SCALE)
    for j in range(-12, 13):
        draw.line((cx - 18 * px, cy + j * px, cx + 18 * px, cy + j * px), fill=GREY, width=SCALE)
    for diameter, fill in ((18, BLACK), (12, WHITE), (6, BLACK)):
        r = diameter / 2 * px
        draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=fill, outline=RED, width=3 * SCALE)
    draw.line((cx - 18 * px, cy, cx + 18 * px, cy), fill=RED, width=3 * SCALE)
    draw.line((cx, cy - 12 * px, cx, cy + 12 * px), fill=RED, width=3 * SCALE)
    draw.rectangle((cx - 18 * px, cy - 12 * px, cx + 18 * px, cy + 12 * px), outline=BLACK, width=3 * SCALE)
    font = ImageFont.truetype(DEFAULT_FONT, int(0.9 * px))
    for text, x, y in (('-18', -18, -13), ('0', 0, -13), ('+18', 18, -13), ('-18', -18, 13), ('0', 0, 13),
                       ('+18', 18, 13), ('+12', -19.5, -12), ('0', -19.5, 0), ('-12', -19.5, 12),
                       ('+12', 19.5, -12), ('0', 19.5, 0), ('-12', 19.5, 12)):
        draw.text((cx + x * px, cy + y * px), text, font=font, fill=BLACK, anchor='mm')
    return image.resize((width // SCALE, height // SCALE), Image.LANCZOS)


def stop_image():
    """Rampadaki "STOP" işareti: yolun tamamını kaplayan 3.0 x 0.5 m'lik şerit (sarı zemin, siyah yazı).

    Renk ve yazı TAHMİNİ: şartname yalnız "stop ifadeleri ile gösterilmiştir" diyor."""
    width, height = 1800 * SCALE, 300 * SCALE
    image = Image.new('RGB', (width, height), (255, 200, 0))
    draw = ImageDraw.Draw(image)
    edge = int(0.05 * height)
    draw.rectangle((0, 0, width, edge), fill=BLACK)
    draw.rectangle((0, height - edge, width, height), fill=BLACK)
    probe = ImageFont.truetype(DEFAULT_FONT, 1000).getbbox('STOP')
    font = ImageFont.truetype(DEFAULT_FONT, int(1000 * 0.55 * height / (probe[3] - probe[1])))
    draw.text((width / 2, height / 2), 'STOP', font=font, fill=BLACK, anchor='mm')
    return image.resize((width // SCALE, height // SCALE), Image.LANCZOS)


def write_surface(path, points):
    """Ön yüzü -x'e (yaklaşan araca) bakan düz bir yüzeyi OBJ olarak yazar.

    points: (sağa, yukarı, u, v) listesi, aracın baktığı yönden saat yönünün tersine.
    Araç +x'e bakarken "sağ" = -y'dir; bu yüzden y = -sağa (yazılar ters çıkmasın diye).
    """
    lines = [f'v 0 {-right:.5f} {up:.5f}' for right, up, _, _ in points]
    lines += [f'vt {u:.5f} {v:.5f}' for _, _, u, v in points]
    lines.append('vn -1 0 0')
    lines.append('f ' + ' '.join(f'{i}/{i}/1' for i in range(1, len(points) + 1)))
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out = sys.argv[1]
    font_file = sys.argv[2] if len(sys.argv) > 2 else DEFAULT_FONT
    os.makedirs(out, exist_ok=True)
    for number in range(1, 12):
        sign_image(number, font_file).save(os.path.join(out, f'tabela_{number}.png'), optimize=True)
    target_image().save(os.path.join(out, 'hedef.png'), optimize=True)
    stop_image().save(os.path.join(out, 'stop.png'), optimize=True)
    # Birim çaplı daire (modelde gerçek çapla ölçeklenir) ve birim kare.
    circle = [(0.5 * math.cos(a), 0.5 * math.sin(a), 0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.sin(a))
              for a in (2 * math.pi * i / 64 for i in range(64))]
    write_surface(os.path.join(out, 'daire.obj'), circle)
    write_surface(os.path.join(out, 'dikdortgen.obj'),
                  [(-0.5, -0.5, 0, 0), (0.5, -0.5, 1, 0), (0.5, 0.5, 1, 1), (-0.5, 0.5, 0, 1)])
    print('üretildi:', ', '.join(sorted(os.listdir(out))))


if __name__ == '__main__':
    main()
