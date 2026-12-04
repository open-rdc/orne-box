#!/usr/bin/env python3
"""つくばworldの地面に航空写真を貼るためのファイルを作る (高精度版 0.05 m/px のみ)。

1. 国土地理院の航空写真タイル (全国最新写真 (シームレス), ズーム 18) を取得し、地図座標 (tsukuba.pcd と同じ x, y) の
   範囲 X_MIN..X_MAX, Y_MIN..Y_MAX に合わせた 0.05 m/px (13800x7800) の画像
   models/tsukuba/materials/textures/tsukuba_aerial.jpg を作る。
   地図の原点は rsf_navigation_executor/config/tsukuba_georef.yaml の map_origin
   (worlds/tsukuba.sdf の spherical_coordinates と同じ)。
   原点のまわりの局所平面 (東 = x, 北 = y) として変換する (範囲内のずれは 1 m 程度以内)。
   写真は 0.48 m/px 相当なので、高密度点群 (2.5 cm, 1.29 億点) の地面点の反射強度 (0.05 m/px) で次の 2 つを行う。
   - 位置ずれ補正: 写真は点群地図に対し一様に 0.2〜0.4 m ほどずれているので、両者をハイパスして正規化相互相関で
     ずれ (dx, dy) を推定 (estimate_offset) し、写真の再サンプリング位置に反映する。シミュレータ座標は点群地図が正。
   - 細部の上乗せ: 点群は memmap をチャンクで 2 パス読む (0.3 m 格子の z 最小値 -> 地面点 z < zmin + 0.12 の
     log1p(強度) を 0.05 m 格子に積算)。強度画像は GaussianBlur (sigma 1.5 px) の正規化畳み込み + medianBlur(3) +
     fastNlMeansDenoising (タイル分割) で整え、fuse_hd で写真の L に高周波 (70 * (I - Ilow)) を足し、
     塗られた所は無彩色寄りにする。色と大まかな明るさは写真のまま。点のない所は写真のまま。
   JPEG は品質 90、クロマ間引きなし (4:4:4) で保存する。
2. Releases から取得した terrain.obj に、x, y から決まる UV を付けた terrain_textured.obj を作る
   (scripts/download_tsukuba_meshes.sh が --obj で呼ぶ)。

出典
  画像: 国土地理院 地理院タイル (全国最新写真 (シームレス))
  点群: map_tc26_gnss_ise-robotics (Tsukuba Challenge 2026 Course, GNSS map)、提供 ISE Robotics、CC BY-NC-SA 4.0、
        入手先 https://github.com/raucha/tc-datasets/tree/add-map (models/tsukuba/NOTICE 参照)

使い方
  画像を作り直す: python3 scripts/make_tsukuba_aerial.py [DENSE_PCD]
    (DENSE_PCD の既定: ~/.cache/tc26_map/cleaned_dense_2p5cm_tsukuba_jgd2024_intensity.pcd。要 numpy, opencv-python、空きメモリ 10 GB 程度)
  メッシュだけ作る: python3 scripts/make_tsukuba_aerial.py --obj terrain.obj terrain_textured.obj
元: kyo0221/rsf_simulator (jazzy, 361239df) scripts/make_tsukuba_aerial.py (さらに元は本ファイル)
"""
import math
import os
import sys
import time
import urllib.request

LAT0, LON0 = 36.08288044139598, 140.07654638977903
X_MIN, X_MAX, Y_MIN, Y_MAX = -130.0, 560.0, -130.0, 260.0   # terrain.obj: x -126.9..556.1, y -126.7..254.7
RES = 0.05          # 画像の解像度 [m/px]
ZOOM = 18
TILE_URL = 'https://cyberjapandata.gsi.go.jp/xyz/seamlessphoto/{z}/{x}/{y}.jpg'

model_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'tsukuba')
mesh_dir = os.path.join(model_dir, 'meshes')
tex_path = os.path.join(model_dir, 'materials', 'textures', 'tsukuba_aerial.jpg')
cache_dir = os.path.join(os.path.expanduser('~'), '.cache', 'gsi_seamlessphoto')
dense_pcd_path = os.path.join(os.path.expanduser('~'), '.cache', 'tc26_map',
                              'cleaned_dense_2p5cm_tsukuba_jgd2024_intensity.pcd')

# GRS80
a = 6378137.0
f = 1 / 298.257222101
e2 = f * (2 - f)
p0 = math.radians(LAT0)
radius_m = a * (1 - e2) / (1 - e2 * math.sin(p0) ** 2) ** 1.5   # 子午線曲率半径
radius_n = a / math.sqrt(1 - e2 * math.sin(p0) ** 2)            # 卯酉線曲率半径


def to_latlon(x, y):
    import numpy as np
    return LAT0 + np.degrees(y / radius_m), LON0 + np.degrees(x / (radius_n * math.cos(p0)))


def to_tile(lat, lon):
    import numpy as np
    n = 2 ** ZOOM
    tx = (lon + 180) / 360 * n
    ty = (1 - np.log(np.tan(np.radians(lat)) + 1 / np.cos(np.radians(lat))) / math.pi) / 2 * n
    return tx, ty


def load_mosaic():
    """範囲を覆う GSI タイルのモザイクを返す (mosaic, tx0, ty0)。無いタイルはダウンロードしてキャッシュする"""
    import cv2
    import numpy as np
    corners = [to_tile(*to_latlon(x, y)) for x in (X_MIN, X_MAX) for y in (Y_MIN, Y_MAX)]
    tx0 = int(min(c[0] for c in corners))
    tx1 = int(max(c[0] for c in corners))
    ty0 = int(min(c[1] for c in corners))
    ty1 = int(max(c[1] for c in corners))
    os.makedirs(cache_dir, exist_ok=True)
    mosaic = np.zeros(((ty1 - ty0 + 1) * 256, (tx1 - tx0 + 1) * 256, 3), np.uint8)
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            fn = os.path.join(cache_dir, '%d_%d_%d.jpg' % (ZOOM, tx, ty))
            if not os.path.exists(fn):
                req = urllib.request.Request(
                    TILE_URL.format(z=ZOOM, x=tx, y=ty), headers={'User-Agent': 'rsf_simulator'})
                data = urllib.request.urlopen(req, timeout=20).read()
                with open(fn + '.part', 'wb') as f_:
                    f_.write(data)
                os.replace(fn + '.part', fn)
                time.sleep(0.2)
            tile = cv2.imread(fn)
            mosaic[(ty - ty0) * 256:(ty - ty0 + 1) * 256, (tx - tx0) * 256:(tx - tx0 + 1) * 256] = tile
    return mosaic, tx0, ty0


def render_photo(mosaic, tx0, ty0, res, dx, dy, band=500):
    """写真を地図座標で東へ dx、北へ dy 動かした画像 (地図の (x, y) には写真の (x - dx, y - dy) を置く)。
    画像の上の行 = Y_MAX、左の列 = X_MIN。大きい画像でも一時配列が増えないよう band 行ずつ作る。"""
    import cv2
    import numpy as np
    w = int(round((X_MAX - X_MIN) / res))
    h = int(round((Y_MAX - Y_MIN) / res))
    xs = X_MIN + (np.arange(w) + 0.5) * res
    out = np.zeros((h, w, 3), np.uint8)
    for r0 in range(0, h, band):
        r1 = min(r0 + band, h)
        ys = Y_MAX - (np.arange(r0, r1) + 0.5) * res
        gx, gy = np.meshgrid(xs - dx, ys - dy)
        lat, lon = to_latlon(gx, gy)
        tx, ty = to_tile(lat, lon)
        out[r0:r1] = cv2.remap(mosaic, ((tx - tx0) * 256).astype(np.float32), ((ty - ty0) * 256).astype(np.float32),
                               cv2.INTER_CUBIC)
    return out


def save_jpeg(path, img, quality=90):
    """品質 quality (既定 90)、クロマ間引きなし (4:4:4) の JPEG で保存する"""
    import cv2
    ok = cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, quality,
                                 cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444])
    if not ok:
        sys.exit('%s を保存できません' % path)


def _highpass(img, w, sigma):
    """重み w の所だけで、大きめのガウシアン (sigma) を引いて局所標準偏差で割る。w=0 の所は 0"""
    import cv2
    import numpy as np
    wb = np.maximum(cv2.GaussianBlur(w, (0, 0), sigma), 1e-6)
    mean = cv2.GaussianBlur(img * w, (0, 0), sigma) / wb
    d = (img - mean) * w
    var = cv2.GaussianBlur(d * d, (0, 0), sigma) / wb
    return np.clip(d / np.sqrt(var + 1e-4 * (1 + float(np.mean(img * img)))), -3, 3) * w


def estimate_offset(photo_gray, inten, conf, res, max_shift_m=3.0):
    """写真と反射強度のずれを推定する。戻り値 (dx_m, dy_m) = 写真を地図座標で東へ dx、北へ dy 動かせば強度と一致する量。

    画像は上の行 = 北、左の列 = 西。ハイパス + 正規化した相互相関 (FFT) を 0.2 m 刻みで探索し、放物線フィットでサブピクセル化。
    """
    import cv2
    import numpy as np
    work = 0.2                                   # 探索の刻み [m/px]
    f = res / work
    photo = np.asarray(photo_gray, np.float32)
    inten = np.asarray(inten, np.float32)
    conf = np.asarray(conf, np.float32)
    if f != 1.0:
        size = (max(int(round(photo.shape[1] * f)), 8), max(int(round(photo.shape[0] * f)), 8))
        cs = cv2.resize(conf, size, interpolation=cv2.INTER_AREA)
        inten = cv2.resize(inten * conf, size, interpolation=cv2.INTER_AREA) / np.maximum(cs, 1e-6)
        photo = cv2.resize(photo, size, interpolation=cv2.INTER_AREA)
        conf = cs
    w = (conf > 0.5).astype(np.float32)
    sigma = 1.0 / work                           # 1 m
    a = _highpass(photo, w, sigma)
    b = _highpass(inten, w, sigma)
    n = int(math.ceil(max_shift_m / work))
    h, wd = a.shape
    fa = np.fft.rfft2(a)
    fb = np.fft.rfft2(b)
    cc = np.fft.irfft2(np.conj(fa) * fb, s=a.shape)      # cc[ty, tx] = sum_q a(q) b(q + t)
    # 重なりの画素数で割る (端の巻き込みと有効画素の違いの補正)
    fw = np.fft.rfft2(w)
    cnt = np.maximum(np.fft.irfft2(np.conj(fw) * fw, s=a.shape), 1.0)
    cc = cc / cnt
    n = min(n, h // 2 - 2, wd // 2 - 2)
    idx_y = np.arange(-n, n + 1) % h
    idx_x = np.arange(-n, n + 1) % wd
    win = cc[np.ix_(idx_y, idx_x)]
    iy, ix = np.unravel_index(int(np.argmax(win)), win.shape)

    def refine(m, i):
        if 0 < i < len(m) - 1:
            d = m[i - 1] - 2 * m[i] + m[i + 1]
            if d < 0:
                return i + 0.5 * (m[i - 1] - m[i + 1]) / d
        return float(i)

    ty = refine(win[:, ix], iy) - n
    tx = refine(win[iy, :], ix) - n
    return float(tx * work), float(-ty * work)           # 行は下 = 南


def _pcd_data_offset(path):
    """binary PCD のデータ部の先頭バイト位置"""
    with open(path, 'rb') as f_:
        off = 0
        while True:
            line = f_.readline()
            if not line:
                sys.exit('%s の DATA 行が見つかりません' % path)
            off += len(line)
            if line.startswith(b'DATA'):
                if b'binary' not in line:
                    sys.exit('%s は binary の PCD ではありません' % path)
                return off


def _pcd_chunks(path, chunk):
    """binary PCD (x y z intensity, float32) を chunk 点ずつ範囲内の点だけ返す (memmap なので全体は読み込まない)"""
    import numpy as np
    mm = np.memmap(path, dtype=np.float32, mode='r', offset=_pcd_data_offset(path)).reshape(-1, 4)
    for i in range(0, len(mm), chunk):
        pts = np.array(mm[i:i + chunk])
        yield pts[(pts[:, 0] > X_MIN) & (pts[:, 0] < X_MAX) & (pts[:, 1] > Y_MIN) & (pts[:, 1] < Y_MAX)]
    del mm


def dense_ground_grids(path, shape, res, chunk=20000000):
    """高密度 PCD の地面点の log1p(強度) の合計 s と点数 c を、画像 (上の行 = Y_MAX) と同じ格子 (shape, res) に積算する。

    1 パス目: 0.3 m 格子の z 最小値。2 パス目: z < zmin + 0.12 の点だけ積算 (範囲外の点は捨てる)。float32 配列 2 枚を返す。
    """
    import numpy as np
    cell = 0.3
    zw = int(math.ceil((X_MAX - X_MIN) / cell))
    zh = int(math.ceil((Y_MAX - Y_MIN) / cell))

    def zcell(pts):
        jx = np.minimum(((pts[:, 0] - X_MIN) / cell).astype(np.int64), zw - 1)
        jy = np.minimum(((pts[:, 1] - Y_MIN) / cell).astype(np.int64), zh - 1)
        return jy * zw + jx

    zmin = np.full(zw * zh, np.inf, np.float32)
    for pts in _pcd_chunks(path, chunk):
        idx = zcell(pts)
        order = np.argsort(pts[:, 2])[::-1]          # 高い順に代入すると、重複する格子では最後 = 最も低い値が残る
        tmp = np.full(zw * zh, np.inf, np.float32)
        tmp[idx[order]] = pts[order, 2]
        np.minimum(zmin, tmp, out=zmin)
        del tmp, order, idx
    n = shape[0] * shape[1]
    s = np.zeros(n, np.float32)
    c = np.zeros(n, np.float32)
    for pts in _pcd_chunks(path, chunk):
        pts = pts[pts[:, 2] < zmin[zcell(pts)] + 0.12]
        ix = np.clip(((pts[:, 0] - X_MIN) / res).astype(np.int64), 0, shape[1] - 1)
        iy = np.clip(((Y_MAX - pts[:, 1]) / res).astype(np.int64), 0, shape[0] - 1)
        flat = iy * shape[1] + ix
        s += np.bincount(flat, weights=np.log1p(pts[:, 3].astype(np.float64)), minlength=n).astype(np.float32)
        c += np.bincount(flat, minlength=n).astype(np.float32)
        del pts, ix, iy, flat
    return s.reshape(shape), c.reshape(shape)


def denoise_nlm_tiled(img_u8, tile=2048, overlap=32, mask=None):
    """cv2.fastNlMeansDenoising (h=12, template 5, search 15) を重なり付きのタイルに分けてかける。

    mask (bool、省略時は全面) に True が 1 つも無いタイルは処理せず入力のまま。
    """
    import cv2
    import numpy as np
    out = img_u8.copy()
    h, w = img_u8.shape
    for r0 in range(0, h, tile):
        for c0 in range(0, w, tile):
            r1, c1 = min(r0 + tile, h), min(c0 + tile, w)
            if mask is not None and not mask[r0:r1, c0:c1].any():
                continue
            a0, b0 = max(r0 - overlap, 0), max(c0 - overlap, 0)
            a1, b1 = min(r1 + overlap, h), min(c1 + overlap, w)
            den = cv2.fastNlMeansDenoising(img_u8[a0:a1, b0:b1], None, 12, 5, 15)
            out[r0:r1, c0:c1] = den[r0 - a0:r1 - a0, c0 - b0:c1 - b0]
    return out


def hd_intensity_from_grids(s, c):
    """積算 (s, c) から強度画像 I (log1p の平均) と確からしさ conf (0..1) を作る (s, c は破壊される)"""
    import cv2
    import numpy as np
    cv2.GaussianBlur(s, (0, 0), 1.5, dst=s)             # 点のすき間を埋める (正規化した畳み込み)
    cv2.GaussianBlur(c, (0, 0), 1.5, dst=c)
    conf = np.clip(c / 0.25, 0, 1).astype(np.float32)
    inten = np.where(c > 1e-3, s / np.maximum(c, 1e-6), 0).astype(np.float32)
    del s, c
    top = 5.1
    good = conf > 0.5
    u8 = np.clip(inten / top * 255, 0, 255).astype(np.uint8)
    u8 = cv2.medianBlur(u8, 3)
    u8 = denoise_nlm_tiled(u8, mask=good)
    inten = np.where(good, u8.astype(np.float32) / 255 * top, inten).astype(np.float32)
    return inten, conf


def fuse_hd(photo_bgr, inten, conf):
    """高精度版の合成: 写真の大まかな明るさ (L) に、強度の高周波成分を足す。conf = 0 の画素は入力と同一。

    w = GaussianBlur(conf, 3 px)、Llow = GaussianBlur(L, 20 px)、Ilow = conf 重み付き正規化 GaussianBlur(I, 20 px)、
    d = clip(70 * (I - Ilow), -50, 140)、L' = w * (Llow + d) + (1 - w) * L。
    a, b は 128 + (ch - 128) * (1 - 0.7 * clip(d / 80, 0, 1) * w) (明るく塗られた所 = 路面ペイントを無彩色寄りに)。
    """
    import cv2
    import numpy as np
    inten = np.asarray(inten, np.float32)
    conf = np.clip(np.asarray(conf, np.float32), 0, 1)
    w = cv2.GaussianBlur(conf, (0, 0), 3.0)
    lab = cv2.cvtColor(photo_bgr, cv2.COLOR_BGR2LAB)
    L = lab[:, :, 0].astype(np.float32)
    Llow = cv2.GaussianBlur(L, (0, 0), 20.0)
    ilow = cv2.GaussianBlur(inten * conf, (0, 0), 20.0)
    ilow /= np.maximum(cv2.GaussianBlur(conf, (0, 0), 20.0), 1e-6)
    d = np.clip(70.0 * (inten - ilow), -50, 140)
    del ilow
    Llow += d                                           # w * (Llow + d) + (1 - w) * L
    Llow -= L
    Llow *= w
    L += Llow
    del Llow
    lab[:, :, 0] = np.clip(L, 0, 255).astype(np.uint8)
    del L
    k = 1.0 - 0.7 * np.clip(d / 80.0, 0, 1) * w
    del d
    for ch in (1, 2):
        lab[:, :, ch] = np.clip(128.0 + (lab[:, :, ch].astype(np.float32) - 128.0) * k, 0, 255).astype(np.uint8)
    del k
    out = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    del lab
    unchanged = w <= 0
    out[unchanged] = photo_bgr[unchanged]               # 点のない所は写真のまま (Lab の往復の丸め誤差も出さない)
    return out


def make_texture(dense_pcd):
    import cv2
    import resource
    t0 = time.time()
    if not os.path.exists(dense_pcd):
        sys.exit('%s がありません (入手先は README の「テクスチャの作り直し」を参照)' % dense_pcd)
    shape = (int(round((Y_MAX - Y_MIN) / RES)), int(round((X_MAX - X_MIN) / RES)))
    mosaic, tx0, ty0 = load_mosaic()
    s, c = dense_ground_grids(dense_pcd, shape, RES)
    print('dense point cloud accumulated: %.0f ground points (%.0f s)' % (float(c.sum()), time.time() - t0))
    inten, conf = hd_intensity_from_grids(s, c)
    del s, c
    print('intensity image done (%.0f s)' % (time.time() - t0))
    # 位置ずれ推定 (estimate_offset は内部で 0.2 m/px に縮小して探索する)
    gray = cv2.cvtColor(render_photo(mosaic, tx0, ty0, RES, 0.0, 0.0), cv2.COLOR_BGR2GRAY)
    dx, dy = estimate_offset(gray, inten, conf, RES)
    del gray
    print('estimated photo offset: east %+.2f m, north %+.2f m (写真を動かす量)' % (dx, dy))
    img = render_photo(mosaic, tx0, ty0, RES, dx, dy)
    del mosaic
    img = fuse_hd(img, inten, conf)
    del inten, conf
    os.makedirs(os.path.dirname(tex_path), exist_ok=True)
    quality = 90
    save_jpeg(tex_path, img, quality)
    print('texture: %s (%dx%d, %.2f m/px, quality %d, %.1f MB)' % (
        os.path.normpath(tex_path), img.shape[1], img.shape[0], RES, quality, os.path.getsize(tex_path) / 1e6))
    print('elapsed %.0f s, peak RSS %.1f GB' % (time.time() - t0, resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6))


def make_textured_obj(src, dst):
    """terrain.obj (f a//n 形式) に x, y から決まる UV を付けて dst に書く"""
    with open(src) as fi, open(dst + '.part', 'w') as fo:
        vt = []
        faces = False
        for line in fi:
            if line.startswith('v '):
                _, x, y, _ = line.split()
                vt.append('vt %.6f %.6f\n' % ((float(x) - X_MIN) / (X_MAX - X_MIN),
                                              (float(y) - Y_MIN) / (Y_MAX - Y_MIN)))
            elif line.startswith('f '):
                if not faces:
                    fo.writelines(vt)   # UV は頂点と同じ番号
                    faces = True
                # f a//n b//n c//n -> f a/a/n ...
                parts = [p.split('/') for p in line.split()[1:]]
                line = 'f ' + ' '.join('%s/%s/%s' % (p[0], p[0], p[2]) for p in parts) + '\n'
            fo.write(line)
    os.replace(dst + '.part', dst)
    print('mesh: %s (%d vertices)' % (dst, len(vt)))


def main():
    args = sys.argv[1:]
    if len(args) == 3 and args[0] == '--obj':
        make_textured_obj(args[1], args[2])
    elif len(args) <= 1 and not (args and args[0].startswith('--')):
        make_texture(args[0] if args else dense_pcd_path)
    else:
        sys.exit('使い方: make_tsukuba_aerial.py [DENSE_PCD] | --obj terrain.obj terrain_textured.obj')


if __name__ == '__main__':
    main()
