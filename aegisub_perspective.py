"""
Aegisub Perspektif Hesaplayıcı
-------------------------------
CLI kullanımı:
    python aegisub_perspective.py "x1,y1,x2,y2,x3,y3,x4,y4"
    python aegisub_perspective.py "x1,y1,x2,y2,x3,y3,x4,y4" --res 1280x720
    python aegisub_perspective.py "x1,y1,x2,y2,x3,y3,x4,y4" --text "Yazı" --font Arial --fontsize 60
        (yazıyı ölçüp yüzeye bozmadan sığdırır; --fit contain|width|height, --scale 0.8)

Çıktı: \\pos \\frx \\fry \\frz \\fscx \\fscy \\fax (+ gerekirse \\org). Gerçek oran
verilmezse --res (script çözünürlüğü) ile video merkezinden tahmin edilir.

GUI kullanımı:
    python aegisub_perspective.py --gui
    python aegisub_perspective.py   (argümansız = GUI açılır)

Köşe sırası: sol_üst, sağ_üst, sağ_alt, sol_alt  (saat yönü)
"""

import sys, math, argparse, re
import numpy as np


# ════════════════════════════════════════════════════════════════
#  HESAPLAMA MOTORU
# ════════════════════════════════════════════════════════════════

def parse_floats(s):
    return list(map(float, re.findall(
        r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?', s)))

def dist(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def parse_res(s):
    """'1920x1080' → (1920.0, 1080.0)"""
    wh = parse_floats(s)
    if len(wh) < 2 or wh[0] <= 0 or wh[1] <= 0:
        raise ValueError("Çözünürlük biçimi WxH olmalı (örn: 1920x1080)")
    return wh[0], wh[1]

def exact_homography(src, dst):
    """4 noktadan 4 noktaya homografi (8x8 doğrusal sistem), H[2,2] = 1."""
    rows, rhs = [], []
    for (x, y), (xp, yp) in zip(src, dst):
        rows.append([x, y, 1, 0, 0, 0, -x*xp, -y*xp]); rhs.append(xp)
        rows.append([0, 0, 0, x, y, 1, -x*yp, -y*yp]); rhs.append(yp)
    try:
        h = np.linalg.solve(np.array(rows, float), np.array(rhs, float))
    except np.linalg.LinAlgError:
        raise ValueError("Köşeler geçerli bir dörtgen oluşturmuyor "
                         "(üç köşe aynı doğru üzerinde olabilir).")
    return np.append(h, 1.0).reshape(3, 3)

def estimate_ratio(A, B, C, D, res):
    """
    Dikdörtgenin gerçek en:boy oranını tek görüntüden tahmin eder
    (Zhang & He): kamera merkezi = video merkezi, odak uzaklığı iki
    dikliği (h1·h2 = 0) sağlayacak şekilde bulunur.
    Dörtgen kameraya neredeyse paralelse (perspektif yoksa) None döner.
    """
    H0 = exact_homography([(0, 0), (1, 0), (1, 1), (0, 1)], [A, B, C, D])
    cx, cy = res[0] / 2, res[1] / 2
    h1, h2 = H0[:, 0], H0[:, 1]
    d = h1[2] * h2[2]
    if abs(d) < 1e-14:
        return None
    f2 = -((h1[0]-cx*h1[2])*(h2[0]-cx*h2[2]) +
           (h1[1]-cy*h1[2])*(h2[1]-cy*h2[2])) / d
    if not f2 > 0:
        return None
    f = math.sqrt(f2)
    if not (0.3 * max(res) < f < 30 * max(res)):
        return None      # makul olmayan odak uzaklığı: tahmin güvenilmez
    n1 = np.array([(h1[0]-cx*h1[2])/f, (h1[1]-cy*h1[2])/f, h1[2]])
    n2 = np.array([(h2[0]-cx*h2[2])/f, (h2[1]-cy*h2[2])/f, h2[2]])
    r = np.linalg.norm(n1) / np.linalg.norm(n2)
    return r if 0.05 < r < 50 else None

def estimate_ratio_prior(A, B, C, D, res, f_scale=0.9):
    """
    Kamera uzaklığı bilinmediğinde yaklaşık oran: odak uzaklığı varsayılır
    (f = f_scale × video genişliği; tipik anime kareleri için 0.5–1.3 arası).
    Yalnızca düzeltme YÖNÜ ve aralığı önermek için kullanılır.
    """
    f = f_scale * max(res)
    cx, cy = res[0] / 2, res[1] / 2
    H0 = exact_homography([(0, 0), (1, 0), (1, 1), (0, 1)], [A, B, C, D])
    def n(h):
        return np.array([(h[0]-cx*h[2])/f, (h[1]-cy*h[2])/f, h[2]])
    d = np.linalg.norm(n(H0[:, 1]))
    if d < 1e-12:
        return None
    r = np.linalg.norm(n(H0[:, 0])) / d
    return r if 0.05 < r < 50 else None

def estimate_ratio_checked(A, B, C, D, res):
    """
    estimate_ratio + güvenlik kontrolü. Köşeleri 1 px kadar oynatıp tahmini
    tekrarlar; sonuç kararsızsa tahmini reddeder.
    Dönüş: (oran ya da None, durum) — durum: 'ok' | 'weak' | 'unstable'
      weak     : perspektif yetersiz, tahmin yapılamadı
      unstable : tahmin köşe hatasına çok duyarlı, güvenilmez
    """
    r = estimate_ratio(A, B, C, D, res)
    if r is None:
        return None, 'weak'
    rng = np.random.default_rng(0)           # her çalıştırmada aynı sonuç
    rs = []
    for _ in range(15):
        q = [(x + rng.normal(0, 1.0), y + rng.normal(0, 1.0)) for x, y in (A, B, C, D)]
        rj = estimate_ratio(*q, res)
        if rj is None:
            return None, 'unstable'
        rs.append(rj)
    rs = np.array(rs)
    if (np.percentile(rs, 90) - np.percentile(rs, 10)) / np.median(rs) > 0.06:
        return None, 'unstable'
    return r, 'ok'

def solve_homography_dlt(src, dst):
    """cv2 olmadan 4 nokta homografisi (DLT)."""
    rows = []
    for (x,y),(xp,yp) in zip(src, dst):
        rows.append([-x,-y,-1, 0, 0, 0, x*xp, y*xp, xp])
        rows.append([ 0, 0, 0,-x,-y,-1, x*yp, y*yp, yp])
    A = np.array(rows)
    _, _, Vt = np.linalg.svd(A)
    return Vt[-1].reshape(3, 3)

def homography_from_corners(A, B, C, D, W, H):
    """cv2 varsa getPerspectiveTransform (daha kararlı), yoksa DLT."""
    src = np.float32([A, B, C, D])
    dst = np.float32([[0,0],[W,0],[W,H],[0,H]])
    try:
        import cv2
        return cv2.getPerspectiveTransform(src, dst)
    except ImportError:
        return solve_homography_dlt(src, dst)

def matrix_to_aegisub(M, A, B, C, D, W, H, alignment=7):
    """
    Köşe geometrisinden Aegisub etiketlerini çıkarır.
    Etiketler doğrudan A, B, D köşelerinden türetilir (C ve M kullanılmaz).

    Renderer (libass / VSFilter) eğmeyi satırın üstünden ölçer ve ölçekle
    birlikte uygular: x = fscx*(x + fax*y),  y = fscy*y
    """
    AB = (B[0]-A[0], B[1]-A[1])
    AD = (D[0]-A[0], D[1]-A[1])
    width = dist(A, B)
    if width < 1e-6:
        raise ValueError("Sol üst ve sağ üst köşe aynı noktada.")

    # AD'yi üst kenar eksenine göre ayır: boyunca (along) ve dik (height)
    ux, uy = AB[0]/width, AB[1]/width
    along  =  AD[0]*ux + AD[1]*uy
    height = -AD[0]*uy + AD[1]*ux
    if height < 1e-6:
        raise ValueError(
            "Dörtgen düz ya da ters: köşe sırasını kontrol edin "
            "(sol üst, sağ üst, sağ alt, sol alt).")

    # frz: Aegisub'da y aşağı pozitif, frz ters yönlü → negatif
    frz  = -math.degrees(math.atan2(AB[1], AB[0]))

    # fscx / fscy: görünen genişlik ve dik yükseklik / gerçek boyut
    fscx = (width / W) * 100
    fscy = (height / H) * 100

    # fax: renderer eğmeyi fscx/fscy ile çarptığı için ters oranla düzeltilir
    fax = (along / height) * (fscy / fscx)

    # pos: metin kutusunun eğilmemiş hizalama noktası
    ax = ((alignment - 1) % 3) / 2          # 0 sol, 0.5 orta, 1 sağ
    ay = 1 - ((alignment - 1) // 3) / 2     # 0 üst, 0.5 orta, 1 alt
    pos_x = A[0] + ax*AB[0] - ay*height*uy
    pos_y = A[1] + ax*AB[1] + ay*height*ux

    return {'pos_x': pos_x, 'pos_y': pos_y,
            'frz': frz, 'fscx': fscx, 'fscy': fscy, 'fax': fax}

# libass / VSFilter kamera uzaklığı (script pikseli). Kamera merkezi \org'tur.
CAMERA_DIST = 312.5

def _decompose(Hs, org, W, H, ax, ay):
    """
    Kaynak düzlemden (0..W, 0..H) ekrana giden Hs homografisini, \\org = org
    için libass'ın dönüşüm modeline ayrıştırır:
        P = (fscx*(u + fax*v) - ax*W*fscx, fscy*v - ay*H*fscy) + (pos - org)
        P → Rz → Rx → Ry → perspektif (uzaklık 312.5), merkez = org
    Dönüş: frx, fry, frz, fscx, fscy, fax ve (pos - org) vektörü.
    """
    f = CAMERA_DIST
    Kinv = np.array([[1/f, 0, -org[0]/f], [0, 1/f, -org[1]/f], [0, 0, 1.0]])
    Hn = Kinv @ Hs
    # Köşeler kameranın önünde olmalı (w > 0); genel işareti düzelt
    ws = [Hn[2, 0]*u + Hn[2, 1]*v + Hn[2, 2] for u, v in ((0,0),(W,0),(W,H),(0,H))]
    if all(w < 0 for w in ws):
        Hn = -Hn
    elif not all(w > 0 for w in ws):
        raise ValueError("Dörtgenin bir kısmı kameranın arkasında kalıyor "
                         "(perspektif çok aşırı).")
    h1, h2, h3 = Hn[:, 0], Hn[:, 1], Hn[:, 2]
    n1 = np.linalg.norm(h1)
    if n1 < 1e-12:
        raise ValueError("Dörtgen çökmüş.")
    R1 = h1 / n1
    a = float(h2 @ R1)
    h2p = h2 - a * R1
    n2 = np.linalg.norm(h2p)
    if n2 < 1e-12:
        raise ValueError("Dörtgen çökmüş.")
    R2 = h2p / n2
    R3 = np.cross(R1, R2)
    R = np.column_stack([R1, R2, R3])
    if R[2, 2] < 1e-3:
        raise ValueError("Dönüş 90° civarında: bu köşelerle \\frx/\\fry çözülemiyor.")
    lam = float(R3 @ h3) / (f * R[2, 2])
    if lam <= 0:
        raise ValueError("Perspektif çözümü bulunamadı (köşeleri kontrol edin).")
    sx, sy, fax = n1 / lam, n2 / lam, a / n1
    t1 = float(R1 @ h3) / lam - f * R[2, 0]
    t2 = float(R2 @ h3) / lam - f * R[2, 1]
    return {
        'frx': math.degrees(math.asin(max(-1.0, min(1.0, R[1, 2])))),
        'fry': math.degrees(math.atan2(-R[0, 2], R[2, 2])),
        'frz': math.degrees(math.atan2(-R[1, 0], R[1, 1])),
        'fscx': sx * 100, 'fscy': sy * 100, 'fax': fax,
        'dpos': (t1 + ax*W*sx, t2 + ay*H*sy),
    }

def _nofax_org(pts):
    """
    \\fax = 0 yapan \\org noktalarının kümesi bir çemberdir (ya da doğru);
    dörtgenin merkezine en yakın noktayı döndürür. (arch1t3cht Aegisub fork'undaki
    "NOFAX" modunun aynı mantığı.)
    """
    q = [np.array(p, float) for p in pts]
    diag, s2, s3 = q[2]-q[0], q[1]-q[2], q[3]-q[2]
    M = np.array([[s2[0], s3[0]], [s2[1], s3[1]]])
    if abs(np.linalg.det(M)) < 1e-12:
        raise ValueError("Dörtgen çökmüş.")
    z1, z3 = np.linalg.solve(M, -diag)
    d1, d2 = q[2]-q[0], q[1]-q[3]
    la = np.linalg.solve(np.array([[d1[0], d2[0]], [d1[1], d2[1]]]), q[3]-q[0])
    mid = q[0] + la[0]*d1
    v1, v3 = q[1]-q[0], q[3]-q[0]
    a = (1-z1)*(1-z3)
    b = z1*v1 + z3*v3 - z1*z3*(v1+v3)
    c = z1*z3*float(v1 @ v3) + (z1-1)*(z3-1)*CAMERA_DIST**2
    t = q[0] - mid
    if abs(a) < 1e-12:
        if float(b @ b) != 0:
            t = t + b * ((c - float(t @ b)) / float(b @ b))
        return tuple(q[0] - t)
    cc = b / (2*a)
    sq = (float(b @ b)/(4*a) - c) / a
    if sq <= 0:
        return tuple(cc)
    r = math.sqrt(sq)
    d = t - cc
    n = float(np.linalg.norm(d))
    t = cc + (np.array([r, 0.0]) if n == 0 else d / n * r)
    return tuple(q[0] - t)

def perspective_tags(A, B, C, D, W, H, alignment=7, nofax=False):
    """
    Dört köşeden tam perspektif etiketleri: \\pos \\frx \\fry \\frz \\fscx \\fscy \\fax.
    Mümkünse \\org = \\pos olacak şekilde çözülür (ayrı \\org gerekmez);
    yakınsamazsa \\org açıkça döndürülür ('org' anahtarı).
    nofax=True: \\org, \\fax = 0 çıkacak şekilde seçilir ve her zaman döndürülür.
    """
    pts = [A, B, C, D]
    for i in range(4):
        p, q, r = pts[i], pts[(i+1) % 4], pts[(i+2) % 4]
        if (q[0]-p[0])*(r[1]-q[1]) - (q[1]-p[1])*(r[0]-q[0]) <= 1e-9:
            raise ValueError(
                "Dörtgen dışbükey değil ya da köşe sırası ters "
                "(sol üst, sağ üst, sağ alt, sol alt — saat yönü).")
    ax = ((alignment - 1) % 3) / 2          # 0 sol, 0.5 orta, 1 sağ
    ay = 1 - ((alignment - 1) // 3) / 2     # 0 üst, 0.5 orta, 1 alt
    Hs = exact_homography([(0, 0), (W, 0), (W, H), (0, H)], pts)

    if nofax:
        org = _nofax_org(pts)
        sol = _decompose(Hs, org, W, H, ax, ay)
        t = {k: sol[k] for k in ('frx', 'fry', 'frz', 'fscx', 'fscy', 'fax')}
        t['fax'] = 0.0 if abs(t['fax']) < 1e-6 else t['fax']
        t['pos_x'], t['pos_y'] = org[0] + sol['dpos'][0], org[1] + sol['dpos'][1]
        t['org'] = org
        return t

    # \org = \pos olacak noktayı ara: dpos(org) = (pos - org) = 0 denklemi.
    # Başlangıç: perspektifsiz çözümün \pos'u; Newton (sayısal Jacobian).
    try:
        a0 = matrix_to_aegisub(None, A, B, C, D, W, H, alignment)
        org = (a0['pos_x'], a0['pos_y'])
    except ValueError:
        w0 = Hs[2, 0]*ax*W + Hs[2, 1]*ay*H + Hs[2, 2]
        org = ((Hs[0, 0]*ax*W + Hs[0, 1]*ay*H + Hs[0, 2]) / w0,
               (Hs[1, 0]*ax*W + Hs[1, 1]*ay*H + Hs[1, 2]) / w0)
    converged = False
    sol = _decompose(Hs, org, W, H, ax, ay)
    for _ in range(40):
        d0 = np.array(sol['dpos'])
        if np.linalg.norm(d0) < 1e-5:
            converged = True
            break
        eps = 0.05
        try:
            cols = []
            for dx, dy in ((eps, 0), (0, eps)):
                s1 = _decompose(Hs, (org[0]+dx, org[1]+dy), W, H, ax, ay)
                cols.append((np.array(s1['dpos']) - d0) / eps)
            step = np.linalg.solve(np.column_stack(cols), -d0)
            cand = (org[0] + step[0], org[1] + step[1])
            sol_new = _decompose(Hs, cand, W, H, ax, ay)
        except (ValueError, np.linalg.LinAlgError):
            break
        org, sol = cand, sol_new
    t = {k: sol[k] for k in ('frx', 'fry', 'frz', 'fscx', 'fscy', 'fax')}
    t['pos_x'], t['pos_y'] = org[0] + sol['dpos'][0], org[1] + sol['dpos'][1]
    t['org'] = None if converged else org
    return t

def measure_text(text, font, size, bold=False, italic=False):
    """
    Yazının %100 ölçekteki kutusu: (genişlik, yükseklik).
    Windows GDI ile ölçülür (VSFilter/Aegisub ile aynı yöntem); libass'a karşı
    sınandı: yükseklik = font boyutu, genişlik ≈ %0.2 içinde aynı.
    Yalnızca tek satırlık, etiketsiz düz metin desteklenir.
    """
    if sys.platform != "win32":
        raise ValueError("Metin ölçümü şimdilik yalnızca Windows'ta destekleniyor.")
    if not text or "\\N" in text or "\\n" in text or "\n" in text or "{" in text:
        raise ValueError("Metin tek satırlık, etiketsiz düz metin olmalı (\\N ve {} yok).")
    font = (font or "").strip()
    if not font or not size or size <= 0:
        raise ValueError("Font adı ve pozitif bir yazı boyutu gerekli.")
    import ctypes
    from ctypes import wintypes

    class LOGFONTW(ctypes.Structure):
        _fields_ = [("lfHeight", wintypes.LONG), ("lfWidth", wintypes.LONG),
                    ("lfEscapement", wintypes.LONG), ("lfOrientation", wintypes.LONG),
                    ("lfWeight", wintypes.LONG), ("lfItalic", wintypes.BYTE),
                    ("lfUnderline", wintypes.BYTE), ("lfStrikeOut", wintypes.BYTE),
                    ("lfCharSet", wintypes.BYTE), ("lfOutPrecision", wintypes.BYTE),
                    ("lfClipPrecision", wintypes.BYTE), ("lfQuality", wintypes.BYTE),
                    ("lfPitchAndFamily", wintypes.BYTE), ("lfFaceName", wintypes.WCHAR * 32)]

    V = ctypes.c_void_p
    gdi = ctypes.windll.gdi32
    gdi.CreateCompatibleDC.restype = V;   gdi.CreateCompatibleDC.argtypes = [V]
    gdi.CreateFontIndirectW.restype = V;  gdi.CreateFontIndirectW.argtypes = [V]
    gdi.SelectObject.restype = V;         gdi.SelectObject.argtypes = [V, V]
    gdi.DeleteObject.argtypes = [V];      gdi.DeleteDC.argtypes = [V]
    gdi.GetTextExtentPoint32W.argtypes = [V, wintypes.LPCWSTR, ctypes.c_int, V]
    gdi.GetTextFaceW.argtypes = [V, ctypes.c_int, V]

    K = 64                                   # alt piksel hassasiyeti için büyük ölç
    lf = LOGFONTW()
    lf.lfHeight = int(round(size * K))       # pozitif = hücre yüksekliği (ASS \fs)
    lf.lfWeight = 700 if bold else 400
    lf.lfItalic = 1 if italic else 0
    lf.lfCharSet = 1; lf.lfOutPrecision = 7; lf.lfQuality = 4
    lf.lfFaceName = font
    hdc = gdi.CreateCompatibleDC(None)
    hf = gdi.CreateFontIndirectW(ctypes.byref(lf))
    old = gdi.SelectObject(hdc, hf)
    try:
        face = ctypes.create_unicode_buffer(64)
        gdi.GetTextFaceW(hdc, 64, face)
        sz = wintypes.SIZE()
        gdi.GetTextExtentPoint32W(hdc, text, len(text), ctypes.byref(sz))
    finally:
        gdi.SelectObject(hdc, old); gdi.DeleteObject(hf); gdi.DeleteDC(hdc)
    if face.value.lower() != font.lower():
        raise ValueError(f"'{font}' fontu bulunamadı (Windows '{face.value}' seçti). "
                         "Font adını stil adıyla birebir yazın.")
    return sz.cx / K, float(size)

def run_calculation(coords_str, alignment=5, res=(1920.0, 1080.0),
                    text=None, font="Arial", fontsize=None, bold=False,
                    italic=False, fit="contain", scale=1.0, nofax=False):
    """
    CLI ve GUI'nin ortak çağırdığı ana hesaplama fonksiyonu.

    text verilirse yazı ölçülür ve dörtgenin (yüzeyin) içine, bozulmadan,
    hizalamaya göre yerleştirilir; fit: 'contain' | 'width' | 'height',
    scale: ek ölçek çarpanı. Verilmezse yazı kutusu dörtgenin tamamıdır.
    """
    nums = parse_floats(coords_str)
    if len(nums) < 8:
        raise ValueError("8 koordinat gerekli (4 köşe x,y)")
    A=(nums[0],nums[1]); B=(nums[2],nums[3])
    C=(nums[4],nums[5]); D=(nums[6],nums[7])
    if fit not in ("contain", "width", "height"):
        raise ValueError("fit: contain, width ya da height olmalı.")

    # Yüzeyin (dörtgenin) gerçek en:boy oranı: köşelerden otomatik tahmin
    ratio, status = estimate_ratio_checked(A, B, C, D, res)
    warnings = []
    if ratio:
        size_mode = f"otomatik tahmin (Zhang-He, {res[0]:.0f}x{res[1]:.0f})"
    else:
        ratio = ((dist(A,B)+dist(D,C)) / 2) / ((dist(A,D)+dist(B,C)) / 2)
        # Karşılıklı kenarlar farkı: sol/sağ (dikey eksen etrafında dönüş) ve
        # üst/alt (yatay eksen etrafında dönüş). Eşik altında kenar ortalaması iyi
        # (ölçüm: medyan hata ~%0.4).
        top, bot, lef, rig = dist(A,B), dist(D,C), dist(A,D), dist(B,C)
        hc = max(lef/rig, rig/lef)
        vc = max(top/bot, bot/top)
        strong = max(hc, vc) > 1.05
        one_axis = strong and min(hc, vc) < 1.02
        if one_axis:
            size_mode = "kenar ortalaması — oran tek eksende belirsiz"
        elif status == 'unstable':
            size_mode = "kenar ortalaması — otomatik tahmin güvenilmez"
        else:
            size_mode = "kenar ortalaması — perspektif yetersiz"
        if one_axis:
            # Tek eksenli eğimde oran hatası açı etiketlerini (\frx \fry \frz \fax)
            # değiştirmez (500 sahnede fark < 0.002°); yalnızca yazının dikey/yatay
            # ölçek oranı (\fscy / \fscx) kayar. Dikey eksen etrafında dönüşte
            # (sol/sağ farklı) genişlik kısalır → oran düşük → yazı dikeyde basık;
            # yatay eksende (üst/alt farklı) tersi. Büyüklük, makul odak uzaklığı
            # aralığından (0.52–1.3 × genişlik) tahmin edilen bir aralıktır.
            ks = []
            for fs_ in (0.52, 1.3):                 # makul odak uzaklığı aralığı
                rp = estimate_ratio_prior(A, B, C, D, res, fs_)
                if rp:
                    ks.append(rp / ratio)
            ks.sort()
            head = ("Yüzey tek eksende eğik: oran köşelerden kesin hesaplanamıyor. "
                    "Açı etiketleri (\\frx, \\fry, \\frz, \\fax) doğru. "
                    "Yazı boyutunu ayarladıktan sonra en/boy oranı bozuksa yalnızca "
                    "\\fscy'yi düzeltin (\\fscx'e dokunmayın): ")
            if len(ks) == 2 and ks[0] > 1.02:
                msg = (f"yazı dikeyde basık (kısa) görünür; \\fscy'yi ×{ks[0]:.2f}–{ks[1]:.2f} "
                       "aralığında ARTIRIN.")
            elif len(ks) == 2 and ks[1] < 0.98:
                msg = (f"yazı dikeyde uzun görünür; \\fscy'yi ×{ks[0]:.2f}–{ks[1]:.2f} "
                       "aralığında AZALTIN.")
            elif len(ks) == 2:
                msg = "değişiklik küçük olmalı; gerekirse \\fscy'yi gözle ayarlayın."
            else:
                msg = ("yazı " + ("dikeyde basık görünürse \\fscy'yi ARTIRIN." if hc > vc
                                  else "dikeyde uzun görünürse \\fscy'yi AZALTIN."))
            warnings.append(head + msg)
        elif strong:
            warnings.append(
                "Perspektif belirgin ama oran güvenilir tahmin edilemedi (köşe hatası "
                "olabilir); kenar ortalaması kullanıldı. Yazı yüzeyde gerilmiş görünebilir: "
                "\\fscx/\\fscy ile telafi edin.")
    H = (dist(A,D)+dist(B,C))/2; W = H*ratio

    M    = homography_from_corners(A, B, C, D, W, H)

    # Yazı kutusunun oturacağı dörtgen ve kutu boyutu
    QA, QB, QC, QD, TW, TH = A, B, C, D, W, H
    if text:
        tw, th = measure_text(text, font, fontsize, bold, italic)
        q = {'contain': min(W/tw, H/th), 'width': W/tw, 'height': H/th}[fit] * scale
        if q <= 0:
            raise ValueError("Ölçek pozitif olmalı.")
        bw, bh = tw*q, th*q
        ax = ((alignment - 1) % 3) / 2
        ay = 1 - ((alignment - 1) // 3) / 2
        x0, y0 = ax*(W-bw), ay*(H-bh)
        Hs = exact_homography([(0, 0), (W, 0), (W, H), (0, H)], [A, B, C, D])
        def proj(u, v):
            p = Hs @ np.array([u, v, 1.0])
            return (p[0]/p[2], p[1]/p[2])
        QA, QB = proj(x0, y0), proj(x0+bw, y0)
        QC, QD = proj(x0+bw, y0+bh), proj(x0, y0+bh)
        TW, TH = tw, th
        size_mode += f"; yazı {tw:.1f}x{th:.1f}px ölçüldü, ×{q:.3f}"

    tags = perspective_tags(QA, QB, QC, QD, TW, TH, alignment, nofax=nofax)
    an = alignment

    t = tags
    if nofax and abs(t['fax']) > 1e-3:
        warnings.append(f"Bu dörtgen için \\fax = 0 yapan bir \\org yok; en yakın seçildi "
                        f"(\\fax = {t['fax']:.4f}). Varsayılan modu kullanın.")
    # Ölçeklenmiş yazı ekrandan genişse libass satırı böler: kaydırmayı kapat
    nowrap = bool(text) and TW * t['fscx'] / 100 > 0.8 * res[0]
    if nowrap:
        size_mode += "; satır kaydırma kapatıldı (\\q2)"
    tag_str = (f"{{\\an{an}"
               + ("\\q2" if nowrap else "")
               + f"\\pos({t['pos_x']:.2f},{t['pos_y']:.2f})"
               + (f"\\org({t['org'][0]:.2f},{t['org'][1]:.2f})" if t['org'] else "")
               + (f"\\frx{t['frx']:.2f}" if abs(t['frx']) >= 0.005 else "")
               + (f"\\fry{t['fry']:.2f}" if abs(t['fry']) >= 0.005 else "")
               + f"\\frz{t['frz']:.2f}"
               f"\\fscx{t['fscx']:.2f}"
               f"\\fscy{t['fscy']:.2f}"
               f"\\fax{t['fax']:.4f}"
               f"}}{text or 'Metin buraya'}")
    return {'A':A,'B':B,'C':C,'D':D,'W':TW,'H':TH,'size_mode':size_mode,
            'matrix':M,'tags':tags,'an':an,'tag_str':tag_str,'warnings':warnings,
            'top':dist(A,B),'bottom':dist(D,C),'left':dist(A,D),'right':dist(B,C)}


# ════════════════════════════════════════════════════════════════
#  CLI
# ════════════════════════════════════════════════════════════════

def cli_main(args):
    try:
        r = run_calculation(args.coord, alignment=args.alignment,
                            res=parse_res(args.res),
                            text=args.text, font=args.font, fontsize=args.fontsize,
                            bold=args.bold, italic=args.italic, fit=args.fit,
                            scale=args.scale, nofax=args.nofax)
    except ValueError as e:
        print(f"Hata: {e}"); sys.exit(1)
    for w in r['warnings']:
        print(f"\nUYARI: {w}")

    print("\n── Köşe Noktaları ───────────────────────────────")
    for k,v in [("A (sol üst)",r['A']),("B (sağ üst)",r['B']),
                ("C (sağ alt)",r['C']),("D (sol alt)",r['D'])]:
        print(f"  {k} : {v}")
    print("\n── Kenar Uzunlukları (ekranda görünen) ──────────")
    for k,v in [("Üst",r['top']),("Alt",r['bottom']),("Sol",r['left']),("Sağ",r['right'])]:
        print(f"  {k:<5}: {v:.1f}px")
    print(f"\n── Gerçek Boyut ({r['size_mode']}) ──────────────")
    print(f"  W={r['W']:.1f}, H={r['H']:.1f}, oran={r['W']/r['H']:.3f}")
    print("\n── Homografi Matrisi ─────────────────────────────")
    for row in r['matrix']:
        print(f"  [{row[0]:10.5f}  {row[1]:10.5f}  {row[2]:10.5f}]")
    t = r['tags']
    print("\n── Aegisub Etiketleri ────────────────────────────")
    print(f"  \\an{r['an']}")
    print(f"  \\pos({t['pos_x']:.2f}, {t['pos_y']:.2f})")
    if t['org']:
        print(f"  \\org({t['org'][0]:.2f}, {t['org'][1]:.2f})")
    print(f"  \\frx{t['frx']:.2f}")
    print(f"  \\fry{t['fry']:.2f}")
    print(f"  \\frz{t['frz']:.2f}")
    print(f"  \\fscx{t['fscx']:.2f}")
    print(f"  \\fscy{t['fscy']:.2f}")
    print(f"  \\fax{t['fax']:.4f}")
    print("\n── Yapıştırmaya Hazır ────────────────────────────")
    print(f"  {r['tag_str']}")
    print("\n── İnce Ayar Rehberi ─────────────────────────────")
    print("  \\fscx  → yazı çok geniş/dar görünüyorsa ±5 adımla ayarla")
    print("  \\fscy  → yazı çok uzun/kısa görünüyorsa ±5 adımla ayarla")
    print("  \\fax   → sol/sağ kenar eğimi tutmuyorsa ±0.01 adımla ayarla")
    print("  \\frz   → üst kenar açısı tutmuyorsa ±0.5 adımla ayarla")
    print("  \\frx/\\fry → perspektif tutmuyorsa ±1 adımla ayarla (önce --res'i kontrol et)\n")


# ════════════════════════════════════════════════════════════════
#  GUI
# ════════════════════════════════════════════════════════════════

DARK_BG="1a1a2e"; PANEL_BG="#16213e"; ACCENT="#e94560"; ACCENT2="#0f3460"
TEXT_LIGHT="#eaeaea"; TEXT_DIM="#8892a4"; INPUT_BG="#0d1b2a"; SUCCESS_BG="#0d2137"
DARK_BG="#1a1a2e"
FNT_TITLE=("Consolas",18,"bold"); FNT_LABEL=("Consolas",10)
FNT_INPUT=("Consolas",11); FNT_RESULT=("Consolas",11)
FNT_TAG=("Consolas",12,"bold"); FNT_SMALL=("Consolas",9)

def gui_main():
    import tkinter as tk
    from tkinter import messagebox

    def _clear(entry, hint):
        if entry.get()==hint: entry.delete(0,"end"); entry.config(fg=TEXT_LIGHT)
    def _restore(entry, hint):
        if entry.get()=="": entry.insert(0,hint); entry.config(fg=TEXT_DIM)

    class CornerEntry(tk.Frame):
        def __init__(self, parent, label, **kw):
            super().__init__(parent, bg=PANEL_BG, **kw)
            tk.Label(self, text=label, font=FNT_LABEL, fg=TEXT_DIM,
                     bg=PANEL_BG, width=12, anchor="w").pack(side="left", padx=(0,10))
            self.x_var=tk.StringVar(); self.y_var=tk.StringVar()
            for var, hint in [(self.x_var,"X"),(self.y_var,"Y")]:
                e = tk.Entry(self, textvariable=var, font=FNT_INPUT,
                             bg=INPUT_BG, fg=TEXT_LIGHT, insertbackground=ACCENT,
                             relief="flat", width=7, highlightthickness=1,
                             highlightbackground=ACCENT2, highlightcolor=ACCENT)
                e.pack(side="left", padx=(0,6))
                e.insert(0, hint)
                e.bind("<FocusIn>",  lambda ev,e=e,h=hint: _clear(e,h))
                e.bind("<FocusOut>", lambda ev,e=e,h=hint: _restore(e,h))
        def get(self):
            try: return (float(self.x_var.get()), float(self.y_var.get()))
            except ValueError: return None

    root = tk.Tk()
    root.title("Aegisub Perspektif Hesaplayıcı")
    root.configure(bg=DARK_BG)
    root.resizable(False, False)

    # İkon — pencere sol üstü + görev çubuğu
    import os, sys
    def _icon_path():
        # PyInstaller exe içinde _MEIPASS'a açar, normal çalışmada script dizini
        base = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(base, 'icon.ico')
    _ico = _icon_path()
    if os.path.exists(_ico):
        root.iconbitmap(_ico)

    # Başlık
    hdr = tk.Frame(root, bg=DARK_BG)
    hdr.pack(fill="x", padx=20, pady=(18,8))
    tk.Label(hdr, text="AEGISUB", font=FNT_TITLE, fg=ACCENT, bg=DARK_BG).pack(side="left")
    tk.Label(hdr, text=" Perspektif Hesaplayıcı", font=FNT_TITLE, fg=TEXT_LIGHT, bg=DARK_BG).pack(side="left")

    # Giriş paneli
    pnl = tk.Frame(root, bg=PANEL_BG, padx=18, pady=14)
    pnl.pack(fill="both", padx=20, pady=(0,4))

    def lbl(t, dim=False):
        tk.Label(pnl, text=t, font=FNT_LABEL, fg=TEXT_DIM if dim else TEXT_LIGHT, bg=PANEL_BG).pack(anchor="w")
    def sep():
        tk.Frame(pnl, height=1, bg=ACCENT2).pack(fill="x", pady=8)

    lbl("Köşe Koordinatları  (saat yönü: sol üst → sağ üst → sağ alt → sol alt)")
    tk.Frame(pnl, height=6, bg=PANEL_BG).pack()

    corners = {}
    for key, label in [("A","▸ Sol Üst"),("B","▸ Sağ Üst"),("C","▸ Sağ Alt"),("D","▸ Sol Alt")]:
        ce = CornerEntry(pnl, label)
        ce.pack(anchor="w", pady=2)
        corners[key] = ce

    sep()
    lbl("Yüzey oranı köşelerden ve video çözünürlüğünden otomatik tahmin edilir.", dim=True)
    tk.Frame(pnl, height=8, bg=PANEL_BG).pack()
    text_on = tk.BooleanVar(value=True)
    tk.Checkbutton(pnl, text="Yazıyı ölçüp yüzeye bozmadan sığdır (Windows)", variable=text_on,
                   bg=PANEL_BG, fg=TEXT_LIGHT, selectcolor=ACCENT2, activebackground=PANEL_BG,
                   activeforeground=TEXT_LIGHT, font=FNT_LABEL,
                   command=lambda: _on_mode()).pack(anchor="w")

    def _entry(parent, var, width):
        return tk.Entry(parent, textvariable=var, font=FNT_INPUT, bg=INPUT_BG,
                        fg=TEXT_LIGHT, insertbackground=ACCENT, relief="flat", width=width,
                        highlightthickness=1, highlightbackground=ACCENT2,
                        highlightcolor=ACCENT)
    def _small(parent, text):
        return tk.Label(parent, text=text, font=FNT_LABEL, fg=TEXT_DIM, bg=PANEL_BG)

    text_var = tk.StringVar(value="Metin buraya"); font_var = tk.StringVar(value="Arial")
    fs_var = tk.StringVar(value="60"); bold_var = tk.BooleanVar(value=False)
    fit_var = tk.StringVar(value="Sığdır"); scale_var = tk.StringVar(value="1.0")

    text_frame = tk.Frame(pnl, bg=PANEL_BG); text_frame.pack(anchor="w", pady=(4,0))
    _small(text_frame, "Metin ").pack(side="left")
    _entry(text_frame, text_var, 22).pack(side="left", padx=(0,8))
    _small(text_frame, "Font ").pack(side="left")
    _entry(text_frame, font_var, 14).pack(side="left")

    text_frame2 = tk.Frame(pnl, bg=PANEL_BG); text_frame2.pack(anchor="w", pady=(4,0))
    _small(text_frame2, "Boyut ").pack(side="left")
    _entry(text_frame2, fs_var, 5).pack(side="left", padx=(0,6))
    tk.Checkbutton(text_frame2, text="Kalın", variable=bold_var, bg=PANEL_BG, fg=TEXT_LIGHT,
                   selectcolor=ACCENT2, activebackground=PANEL_BG, activeforeground=TEXT_LIGHT,
                   font=FNT_LABEL).pack(side="left", padx=(0,8))
    _small(text_frame2, "Yerleşim ").pack(side="left")
    om = tk.OptionMenu(text_frame2, fit_var, "Sığdır", "Genişliğe", "Yüksekliğe")
    om.config(font=FNT_LABEL, bg=ACCENT2, fg=TEXT_LIGHT, activebackground=ACCENT,
              activeforeground="white", relief="flat", highlightthickness=0)
    om.pack(side="left", padx=(0,8))
    _small(text_frame2, "Ölçek × ").pack(side="left")
    _entry(text_frame2, scale_var, 5).pack(side="left")

    # Hizalama (\an): numpad düzeni — 7 8 9 / 4 5 6 / 1 2 3
    align_var = tk.IntVar(value=5)
    align_frame = tk.Frame(pnl, bg=PANEL_BG); align_frame.pack(anchor="w", pady=(8,0))
    _small(align_frame, "Hizalama (\\an)  ").pack(side="left", anchor="n")
    align_grid = tk.Frame(align_frame, bg=PANEL_BG); align_grid.pack(side="left")
    for i, n in enumerate([7, 8, 9, 4, 5, 6, 1, 2, 3]):
        tk.Radiobutton(align_grid, text=str(n), variable=align_var, value=n, indicatoron=0,
                       width=3, bd=0, relief="flat", font=FNT_SMALL, bg=ACCENT2, fg=TEXT_LIGHT,
                       selectcolor=ACCENT, activebackground=ACCENT, activeforeground="white",
                       cursor="hand2").grid(row=i // 3, column=i % 3, padx=1, pady=1)
    _small(align_frame, "  yazı bu noktadan yüzeye oturur").pack(side="left", anchor="s")

    nofax_var = tk.BooleanVar(value=False)
    tk.Checkbutton(pnl, text="\\fax = 0 olacak şekilde \\org seç (alternatif sonuç)", variable=nofax_var,
                   font=FNT_SMALL, bg=PANEL_BG, fg=TEXT_LIGHT, selectcolor=ACCENT2,
                   activebackground=PANEL_BG, activeforeground=TEXT_LIGHT,
                   cursor="hand2").pack(anchor="w", pady=(8,0))

    def _on_mode():
        ta = "normal" if text_on.get() else "disabled"
        for fr in (text_frame, text_frame2):
            for w in fr.winfo_children():
                try: w.config(state=ta)
                except: pass
    _on_mode()

    res_frame = tk.Frame(pnl, bg=PANEL_BG); res_frame.pack(anchor="w", pady=(10,0))
    tk.Label(res_frame, text="Video çözünürlüğü  ", font=FNT_LABEL, fg=TEXT_DIM, bg=PANEL_BG).pack(side="left")
    res_w_var=tk.StringVar(value="1920"); res_h_var=tk.StringVar(value="1080")
    for i, var in enumerate([res_w_var, res_h_var]):
        if i: tk.Label(res_frame, text=" x ", font=FNT_LABEL, fg=TEXT_DIM, bg=PANEL_BG).pack(side="left")
        tk.Entry(res_frame, textvariable=var, font=FNT_INPUT, bg=INPUT_BG,
                 fg=TEXT_LIGHT, insertbackground=ACCENT, relief="flat", width=6,
                 highlightthickness=1, highlightbackground=ACCENT2,
                 highlightcolor=ACCENT).pack(side="left")
    tk.Label(res_frame, text="  (Otomatik oran tahmini için)", font=FNT_SMALL, fg=TEXT_DIM, bg=PANEL_BG).pack(side="left")
    sep()

    tk.Button(pnl, text="  HESAPLA  ", font=("Consolas",12,"bold"),
              bg=ACCENT, fg="white", relief="flat", activebackground="#c73652",
              activeforeground="white", cursor="hand2", padx=14, pady=6,
              command=lambda: _calculate()).pack(anchor="w")

    # Sonuç paneli
    res_outer = tk.Frame(root, bg=DARK_BG)
    res_outer.pack(fill="both", padx=20, pady=(4,16))
    res = tk.Frame(res_outer, bg=SUCCESS_BG, padx=18, pady=14)
    res.pack(fill="both")
    tk.Label(res, text="Sonuç", font=FNT_LABEL, fg=TEXT_DIM, bg=SUCCESS_BG).pack(anchor="w")
    tk.Frame(res, height=6, bg=SUCCESS_BG).pack()

    tag_vars = {}
    grid = tk.Frame(res, bg=SUCCESS_BG); grid.pack(anchor="w", fill="x")
    for i,(tag,desc) in enumerate([("\\pos","Konum"),("\\org","Dönme merkezi"),
                                    ("\\frx","X rotasyonu"),("\\fry","Y rotasyonu"),
                                    ("\\frz","Z rotasyonu"),
                                    ("\\fscx","Yatay ölçek"),("\\fscy","Dikey ölçek"),("\\fax","Yamuk")]):
        r_, c_ = i % 4, (i // 4) * 3
        tk.Label(grid, text=tag, font=("Consolas",11,"bold"), fg=ACCENT,
                 bg=SUCCESS_BG, width=6, anchor="w").grid(row=r_, column=c_, sticky="w", pady=2)
        tk.Label(grid, text=desc, font=FNT_SMALL, fg=TEXT_DIM,
                 bg=SUCCESS_BG, width=13, anchor="w").grid(row=r_, column=c_+1, sticky="w")
        v=tk.StringVar(value="—"); tag_vars[tag]=v
        tk.Label(grid, textvariable=v, font=FNT_RESULT, fg=TEXT_LIGHT, width=16,
                 bg=SUCCESS_BG, anchor="w").grid(row=r_, column=c_+2, sticky="w", padx=(8,16))

    tk.Frame(res, height=10, bg=SUCCESS_BG).pack()
    tk.Label(res, text="Yapıştırmaya hazır:", font=FNT_LABEL, fg=TEXT_DIM, bg=SUCCESS_BG).pack(anchor="w")
    tk.Frame(res, height=4, bg=SUCCESS_BG).pack()

    tag_row = tk.Frame(res, bg=SUCCESS_BG); tag_row.pack(fill="x")
    full_tag_var = tk.StringVar(value="")
    tk.Entry(tag_row, textvariable=full_tag_var, font=FNT_TAG, bg=INPUT_BG, fg=ACCENT,
             insertbackground=ACCENT, relief="flat", highlightthickness=1,
             highlightbackground=ACCENT2, highlightcolor=ACCENT,
             state="readonly", readonlybackground=INPUT_BG, width=52
             ).pack(side="left", fill="x", expand=True)
    tk.Button(tag_row, text="Kopyala", font=FNT_LABEL, bg=ACCENT2, fg=TEXT_LIGHT,
              relief="flat", cursor="hand2", activebackground=ACCENT,
              activeforeground="white", padx=10,
              command=lambda: _copy()).pack(side="left", padx=(8,0))

    size_info_var = tk.StringVar(value="")
    tk.Label(res, textvariable=size_info_var, font=FNT_SMALL, wraplength=520,
             justify="left", fg=TEXT_DIM, bg=SUCCESS_BG).pack(anchor="w", pady=(6,0))
    warn_var = tk.StringVar(value="")
    tk.Label(res, textvariable=warn_var, font=FNT_SMALL, wraplength=520,
             justify="left", fg=ACCENT, bg=SUCCESS_BG).pack(anchor="w", pady=(4,0))

    def _calculate():
        pts = {}
        for k, ce in corners.items():
            pt = ce.get()
            if pt is None:
                messagebox.showerror("Hata", f"{k} köşesi için geçerli koordinat girin.")
                return
            pts[k] = pt
        coords_str = ",".join(f"{pts[k][0]},{pts[k][1]}" for k in ["A","B","C","D"])
        kw = {}
        if text_on.get():
            try:
                kw = dict(text=text_var.get(), font=font_var.get().strip(),
                          fontsize=float(fs_var.get()), bold=bold_var.get(),
                          fit={"Sığdır":"contain","Genişliğe":"width","Yüksekliğe":"height"}[fit_var.get()],
                          scale=float(scale_var.get()))
            except ValueError:
                messagebox.showerror("Hata","Geçerli yazı boyutu ve ölçek girin."); return
        try:
            res = parse_res(f"{res_w_var.get()}x{res_h_var.get()}")
            r = run_calculation(coords_str, res=res, alignment=align_var.get(), nofax=nofax_var.get(), **kw)
        except Exception as ex:
            messagebox.showerror("Hesaplama Hatası", str(ex)); return
        t = r['tags']
        tag_vars["\\pos"].set(f"({t['pos_x']:.2f}, {t['pos_y']:.2f})")
        tag_vars["\\org"].set(f"({t['org'][0]:.2f}, {t['org'][1]:.2f})" if t['org'] else "= \\pos")
        tag_vars["\\frx"].set(f"{t['frx']:.2f}°")
        tag_vars["\\fry"].set(f"{t['fry']:.2f}°")
        tag_vars["\\frz"].set(f"{t['frz']:.2f}°")
        tag_vars["\\fscx"].set(f"{t['fscx']:.2f}%")
        tag_vars["\\fscy"].set(f"{t['fscy']:.2f}%")
        tag_vars["\\fax"].set(f"{t['fax']:.4f}")
        full_tag_var.set(r['tag_str'])
        warn_var.set("⚠ " + " ".join(r['warnings']) if r['warnings'] else "")
        size_info_var.set(f"{'Yazı kutusu' if kw else 'Gerçek boyut'}: {r['W']:.0f}×{r['H']:.0f}px  "
                          f"(oran {r['W']/r['H']:.2f}:1)  —  {r['size_mode']}")

    def _copy():
        text = full_tag_var.get()
        if text:
            root.clipboard_clear(); root.clipboard_append(text)
            messagebox.showinfo("Kopyalandı","Etiket panoya kopyalandı.")

    root.update_idletasks()
    sw,sh=root.winfo_screenwidth(),root.winfo_screenheight()
    w,h=root.winfo_width(),root.winfo_height()
    root.geometry(f"+{(sw-w)//2}+{(sh-h)//2}")
    root.mainloop()


# ════════════════════════════════════════════════════════════════
#  GİRİŞ NOKTASI
# ════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description="Dörtgen köşelerinden Aegisub perspektif etiketleri üretir.")
    parser.add_argument("coord", nargs="?", default=None,
        metavar="<Koordinatlar>",
        help='8 koordinat: "x1,y1,x2,y2,x3,y3,x4,y4"')
    parser.add_argument("--gui", action="store_true", help="Grafik arayüzü aç")
    parser.add_argument("--alignment", type=int, default=5,
        choices=[1,2,3,4,5,6,7,8,9], help="Aegisub hizalama (\\an). Varsayılan: 5")
    parser.add_argument("--res", type=str, default="1920x1080",
        metavar="WxH", help="Script (PlayRes) çözünürlüğü; en:boy tahmininde kamera "
                            "merkezi olarak kullanılır. Varsayılan: 1920x1080")
    parser.add_argument("--text", type=str, default=None,
        help="Yazıyı ölçüp yüzeye bozmadan sığdır (tek satır, düz metin; "
             "--fontsize gerekir). Windows'ta GDI ile ölçülür.")
    parser.add_argument("--font", type=str, default="Arial", help="--text için font adı")
    parser.add_argument("--fontsize", type=float, default=None, help="--text için \\fs boyutu")
    parser.add_argument("--bold", action="store_true", help="--text kalın")
    parser.add_argument("--italic", action="store_true", help="--text italik")
    parser.add_argument("--fit", choices=["contain", "width", "height"], default="contain",
        help="--text yerleşimi: contain (tamamı sığsın), width, height. Varsayılan: contain")
    parser.add_argument("--scale", type=float, default=1.0,
        help="--text için ek ölçek çarpanı (örn: 0.8)")
    parser.add_argument("--nofax", action="store_true",
        help="\\org'u \\fax = 0 çıkacak şekilde seç (etikette \\org yazılır)")
    args = parser.parse_args()

    if args.gui or args.coord is None:
        gui_main()
    else:
        cli_main(args)

if __name__ == "__main__":
    main()