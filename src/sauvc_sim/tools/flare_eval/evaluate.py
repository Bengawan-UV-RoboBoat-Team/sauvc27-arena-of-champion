#!/usr/bin/env python3
"""Evaluasi detektor flare di dataset Gazebo (capture.py) terhadap proyeksi ground truth.

TP  : box label flare_X yang tengah-x-nya dekat GT flare_X dan tumpang vertikal >= 30%.
FP  : box label flare_* lain (warna salah, pengecoh, atau tidak ada apa-apa).
Recall dihitung per jarak, hanya untuk GT yang tingginya >= 15 px di dalam gambar.

Pakai: python3 evaluate.py <dataset> [module:factory] [--dump dir]
  default module:factory = detector:make (FlareDetector repo AUV dengan rentang params.yaml).
  --dump: simpan gambar false positive (kotak merah) untuk dilihat.
"""
import importlib
import json
import sys
from collections import defaultdict

import cv2

from scene import FLARES, Camera, H, W, load_objects

BINS = [(0, 2), (2, 4), (4, 6), (6, 8), (8, 10), (10, 99)]


def match(box, gt):
    (gx0, gy0, gx1, gy1) = gt
    bx = 0.5 * (box[0] + box[2])
    gcx = 0.5 * (gx0 + gx1)
    tol = max(6.0, 0.5 * (gx1 - gx0) + 4)
    ov = min(box[3], gy1) - max(box[1], gy0)
    return abs(bx - gcx) <= tol and ov >= 0.3 * min(box[3] - box[1], gy1 - gy0)


def run(dataset, factory, dump=None):
    meta = json.load(open(f'{dataset}/meta.json'))
    objects = load_objects(dataset)
    det = factory()
    tp = defaultdict(int)
    fp = defaultdict(int)
    gt_n = defaultdict(lambda: defaultdict(int))
    gt_hit = defaultdict(lambda: defaultdict(int))
    fp_cause = defaultdict(lambda: defaultdict(int))
    fps = []
    for m in meta:
        cam = Camera(m['pos'], m['quat'])
        bgr = cv2.imread(f"{dataset}/{m['file']}")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        boxes = [b for b in det.detect(rgb) if b.label in FLARES]
        gts = {}
        for o in objects:
            g = cam.gt_box(o)
            if g is not None:
                gts[o['name']] = (o, g)
        used = set()
        for b in boxes:
            bb = (b.x1, b.y1, b.x2, b.y2)
            ok = False
            if b.label in gts and match(bb, gts[b.label][1][0]):
                ok = True
                used.add(b.label)
                tp[b.label] += 1
            if not ok:
                fp[b.label] += 1
                cause = 'kosong'
                for name, (o, (gb, dist)) in gts.items():
                    if match(bb, gb):
                        cause = name
                        break
                fp_cause[b.label][cause] += 1
                fps.append((m['file'], b.label, cause, bb))
        for name in FLARES:
            if name not in gts:
                continue
            gb, dist = gts[name][1]
            vis_h = min(gb[3], H - 1) - max(gb[1], 0)
            inside = 0 <= 0.5 * (gb[0] + gb[2]) <= W - 1
            if vis_h < 15 or not inside:
                continue
            k = next(i for i, (lo, hi) in enumerate(BINS) if lo <= dist < hi)
            gt_n[name][k] += 1
            if name in used:
                gt_hit[name][k] += 1
    print(f'dataset {dataset}: {len(meta)} gambar')
    print(f'{"label":13s} {"TP":>4s} {"FP":>4s} {"presisi":>8s}   recall per jarak ' +
          ' '.join(f'{lo}-{hi}m' if hi < 99 else f'>{lo}m' for lo, hi in BINS))
    tot_tp = tot_fp = 0
    for name in FLARES:
        p = tp[name] / max(1, tp[name] + fp[name])
        tot_tp += tp[name]
        tot_fp += fp[name]
        rec = ' '.join(f'{gt_hit[name][k]:>2d}/{gt_n[name][k]:<3d}' for k in range(len(BINS)))
        print(f'{name:13s} {tp[name]:4d} {fp[name]:4d} {p:8.3f}   {rec}')
        if fp[name]:
            print(f'{"":13s} FP dari: {dict(fp_cause[name])}')
    print(f'{"total":13s} {tot_tp:4d} {tot_fp:4d} {tot_tp / max(1, tot_tp + tot_fp):8.3f}')
    if dump:
        import os
        os.makedirs(dump, exist_ok=True)
        for f, lab, cause, bb in fps[:40]:
            img = cv2.imread(f'{dataset}/{f}')
            cv2.rectangle(img, (int(bb[0]) - 3, int(bb[1]) - 3), (int(bb[2]) + 3, int(bb[3]) + 3), (0, 0, 255), 1)
            cv2.putText(img, f'FP {lab} ({cause})', (10, 20), 0, 0.6, (0, 0, 255), 2)
            cv2.imwrite(f'{dump}/{f[:-4]}_{lab}.jpg', img)
    return tp, fp


if __name__ == '__main__':
    ds = sys.argv[1]
    spec = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else 'detector:make'
    mod, fn = spec.split(':')
    dump = sys.argv[sys.argv.index('--dump') + 1] if '--dump' in sys.argv else None
    run(ds, getattr(importlib.import_module(mod), fn), dump)
