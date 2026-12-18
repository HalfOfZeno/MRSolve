import sys, os, hashlib, copy
sys.path.insert(0, '/home/claude/w')
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.oxml.ns import qn
from lxml import etree
from PIL import Image
from notes_his import HIS
from newslides import S

BASE = '/home/claude/w/base.pptx'
OUT = sys.argv[1] if len(sys.argv) > 1 else '/home/claude/w/out.pptx'
prs = Presentation(BASE)
L_SEC = prs.slide_layouts[4]
L_C2 = prs.slide_layouts[7]
WHITE = RGBColor(255, 255, 255); GREY = RGBColor(0xC8, 0xC8, 0xC8)
EQ_IN_PER_PX = 0.0023

def proc(path):
    if path.lower().endswith('.jpg'):
        return path
    from collections import Counter
    from PIL import ImageChops
    im = Image.open(path)
    if im.mode in ('P', 'LA'): im = im.convert('RGBA')
    if im.mode == 'RGBA':
        bgim = Image.new('RGB', im.size, (255, 255, 255)); bgim.paste(im, mask=im.split()[3]); rgb = bgim
    else:
        rgb = im.convert('RGB')
    w, h = rgb.size
    border = [rgb.getpixel((x, 0)) for x in range(0, w, 3)] + [rgb.getpixel((x, h-1)) for x in range(0, w, 3)] + \
             [rgb.getpixel((0, y)) for y in range(0, h, 3)] + [rgb.getpixel((w-1, y)) for y in range(0, h, 3)]
    bg = Counter(border).most_common(1)[0][0]
    diff = ImageChops.difference(rgb, Image.new('RGB', rgb.size, bg)).convert('L').point(lambda v: 255 if v > 30 else 0)
    bb = diff.getbbox()
    if bb: rgb = rgb.crop(bb)
    w, h = rgb.size; p = int(0.035 * max(w, h))
    out = Image.new('RGB', (w + 2 * p, h + 2 * p), bg); out.paste(rgb, (p, p))
    fn = '/home/claude/w/proc2/' + hashlib.md5(path.encode()).hexdigest()[:10] + '.png'
    out.save(fn, optimize=True)
    return fn

def fit(path, bx, by, bw, bh, valign='middle'):
    w, h = Image.open(path).size
    s = min(bw / w, bh / h)
    W, H = w * s, h * s
    x = bx + (bw - W) / 2
    y = by + (bh - H) / 2 if valign == 'middle' else by
    return x, y, W, H

def card(slide, src, bx, by, bw, bh, valign='middle', radius=0.2):
    p = proc(src)
    x, y, W, H = fit(p, bx, by, bw, bh, valign)
    pic = slide.shapes.add_picture(p, Inches(x), Inches(y), Inches(W), Inches(H))
    geom = pic._element.spPr.find(qn('a:prstGeom'))
    geom.set('prst', 'roundRect')
    av = geom.find(qn('a:avLst'))
    if av is None: av = etree.SubElement(geom, qn('a:avLst'))
    gd = etree.SubElement(av, qn('a:gd')); gd.set('name', 'adj')
    gd.set('fmla', 'val %d' % int(min(radius / min(W, H), 0.5) * 100000))
    pic._element.nvPicPr.cNvPr.set('descr', os.path.basename(src))
    return x, y, W, H

def eqpic(slide, src, x, y, maxw=5.8):
    w, h = Image.open(src).size
    W, H = w * EQ_IN_PER_PX, h * EQ_IN_PER_PX
    if W > maxw: H *= maxw / W; W = maxw
    pic = slide.shapes.add_picture(src, Inches(x), Inches(y), Inches(W), Inches(H))
    pic._element.nvPicPr.cNvPr.set('descr', 'equation')
    return H

def text(slide, x, y, w, h, runs, anchor='top', align=PP_ALIGN.LEFT, space=4):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame; tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = {'top': MSO_ANCHOR.TOP, 'bottom': MSO_ANCHOR.BOTTOM, 'middle': MSO_ANCHOR.MIDDLE}[anchor]
    first = True
    for (t, size, bold, color) in runs:
        para = tf.paragraphs[0] if first else tf.add_paragraph(); first = False
        para.alignment = align; para.space_after = Pt(space)
        r = para.add_run(); r.text = t
        r.font.size = Pt(size); r.font.bold = bold; r.font.color.rgb = color
    return tb

def strip_ph(slide, keep_title=False):
    for ph in list(slide.placeholders):
        if keep_title and ph.placeholder_format.type is not None and ph.placeholder_format.idx == 0:
            continue
        ph._element.getparent().remove(ph._element)

def set_title(slide, t):
    for ph in slide.placeholders:
        if ph.placeholder_format.idx == 0:
            ph.text_frame.text = t
            return ph

def key_block(slide, x, y, w, key):
    num, lab = key
    text(slide, x, y, w, 0.62, [(num, 34, True, WHITE)])
    text(slide, x, y + 0.66, w, 0.5, [(lab, 12, False, GREY)])
    return 1.2

def pointers_block(slide, x, y, w, pts, size=14):
    h = 0.42 * len(pts)
    text(slide, x, y, w, h, [(p, size, False, WHITE) for p in pts], space=6)
    return h

def build(spec):
    k = spec['kind']
    if k == 'section':
        s = prs.slides.add_slide(L_SEC)
        for ph in list(s.placeholders):
            if ph.placeholder_format.idx != 0: ph._element.getparent().remove(ph._element)
        set_title(s, spec['title'])
    elif k == 'full':
        s = prs.slides.add_slide(L_SEC); strip_ph(s)
        card(s, spec['fig'], 0.5, 0.28, 12.33, 6.94, radius=0.3)
    elif k == 'side':
        s = prs.slides.add_slide(L_SEC); strip_ph(s)
        card(s, spec['fig'], 0.35, 0.35, 9.25, 6.8, radius=0.25)
        y = 0.75
        if spec.get('key'): y += key_block(s, 9.85, y, 3.15, spec['key']) + 0.25
        pointers_block(s, 9.85, y, 3.15, spec.get('pointers', []))
    elif k == 'two':
        s = prs.slides.add_slide(L_SEC); strip_ph(s)
        boxes = [(0.3, 0.4, 6.3, 5.9), (6.73, 0.4, 6.3, 5.9)]
        dims = [fit(proc(f), *b) for f, b in zip(spec['figs'], boxes)]
        H = max(d[3] for d in dims)
        top = 0.4 + (5.9 - H) / 2 - 0.2
        for i, (f, b) in enumerate(zip(spec['figs'], boxes)):
            x, y, W, Hh = card(s, f, b[0], top, b[2], H, radius=0.18)
            if spec.get('pointers'):
                text(s, x, top + H + 0.15, max(W, 4.5), 0.6, [(spec['pointers'][i], 13, False, WHITE)])
    elif k in ('eq', 'glance'):
        s = prs.slides.add_slide(L_C2)
        for ph in list(s.placeholders):
            if ph.placeholder_format.idx != 0: ph._element.getparent().remove(ph._element)
        t = set_title(s, spec['title'])
        pf = proc(spec['fig']); iw, ih = Image.open(pf).size
        wide = k == 'eq' and iw / ih >= 2.2
        if wide:
            t.left, t.top, t.width, t.height = Emu(418853), Emu(263106), Inches(6.4), Emu(985658)
            card(s, spec['fig'], 0.45, 3.35, 12.45, 3.85, radius=0.22)
            y = 1.25
            for e in spec['eqs']:
                y += eqpic(s, e, 0.46, y, maxw=6.0) + 0.18
            y2 = 0.55
            if spec.get('key'):
                y2 += key_block(s, 7.2, y2, 5.6, spec['key']) + 0.1
            pointers_block(s, 7.2, y2, 5.6, spec.get('pointers', []))
        else:
            t.left, t.top, t.width, t.height = Emu(418853), Emu(263106), Inches(6.4), Emu(985658)
            card(s, spec['fig'], 6.15, 0.45, 6.9, 6.6, radius=0.22)
        y = 1.45
        if k == 'eq' and not wide:
            for e in spec['eqs']:
                y += eqpic(s, e, 0.46, y, maxw=5.5) + 0.22
            y += 0.15
            if spec.get('key'):
                y += key_block(s, 0.46, y, 5.5, spec['key']) + 0.15
            pointers_block(s, 0.46, y, 5.5, spec.get('pointers', []))
        elif spec.get('stats'):
            st = spec['stats']
            # first stat large, rest 2x2
            text(s, 0.46, 1.5, 5.5, 0.75, [(st[0][0], 44, True, WHITE)])
            text(s, 0.46, 2.3, 5.5, 0.4, [(st[0][1], 12, False, GREY)])
            for i, (num, lab) in enumerate(st[1:]):
                cx = 0.46 + (i % 2) * 2.8; cy = 3.15 + (i // 2) * 1.55
                text(s, cx, cy, 2.7, 0.6, [(num, 30, True, WHITE)])
                text(s, cx, cy + 0.62, 2.7, 0.5, [(lab, 12, False, GREY)])
        elif spec.get('plan'):
            for i, p in enumerate(spec['plan']):
                head, _, rest = p.partition(': ')
                text(s, 0.46, 1.6 + i * 1.2, 5.5, 1.1, [(f'{i+1}  {head}', 18, True, WHITE), (rest, 13, False, GREY)], space=2)
    else:
        raise ValueError(k)
    s.notes_slide.notes_text_frame.text = spec['notes']
    return s

# notes for his slides
orig = list(prs.slides)
for i, sl in enumerate(orig, 1):
    ntf = sl.notes_slide.notes_text_frame
    if not ntf.text.strip():
        ntf.text = HIS[i]

sldIdLst = prs.slides._sldIdLst
orig_ids = list(sldIdLst)[:42]
after_map = {}
for spec in S:
    s = build(spec)
    after_map.setdefault(spec['after'], []).append(list(sldIdLst)[-1])
order = []
for i, e in enumerate(orig_ids, 1):
    order.append(e)
    order.extend(after_map.get(i, []))
for e in list(sldIdLst): sldIdLst.remove(e)
for e in order: sldIdLst.append(e)
prs.save(OUT)
print('slides', len(prs.slides._sldIdLst))
