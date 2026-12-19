# -*- coding: utf-8 -*-
"""
固定翼无人机螺旋桨参数化建模脚本 (Fusion 360 Python API)

参数来源: 同目录下的 propeller_params.csv (不存在时自动生成模板)
改 CSV 的"值"列即可生成不同直径/螺距/叶数的螺旋桨, 不用改脚本。

用法: Fusion 360 -> 实用程序 -> 实用程序▾ -> 脚本和附加模块 -> PropellerBuilder -> 运行
目录: 默认 = 本脚本所在文件夹(相对路径), CSV/日志/导出文件都在这里; 见下方 OUT_DIR
"""
import adsk.core, adsk.fusion
import math, traceback, os, csv, re

# ---- 目录(相对路径, 跟着脚本走) ----
# 留空 '' = 自动取本脚本所在文件夹: propeller_params.csv、propeller_build.log 和导出的
#          .f3d/.step/.stl 都读写在这个文件夹里, 换电脑/挪目录不用改任何路径。
# 如需强行指定别的目录, 在这里填绝对路径即可, 例如 r'D:\my_props'
OUT_DIR = ''


def _dir_from_registry():
    """兜底: 极老版本 Fusion 的脚本里拿不到 __file__ 时, 从 Fusion 的脚本注册表反查脚本路径"""
    try:
        base = os.path.join(os.environ.get('APPDATA', ''), 'Autodesk', 'Autodesk Fusion 360')
        for name in os.listdir(base):
            info = os.path.join(base, name, 'JSLoadedScriptsinfo')
            if not os.path.isfile(info):
                continue
            txt = open(info, 'r', encoding='utf-8', errors='ignore').read()
            m = re.search(r'"name"\s*:\s*"PropellerBuilder"\s*,\s*"path"\s*:\s*"([^"]+)"', txt)
            if m:
                return os.path.dirname(os.path.abspath(m.group(1)))
    except Exception:
        pass
    return None


def _resolve_out_dir():
    if str(OUT_DIR).strip():
        return os.path.abspath(str(OUT_DIR).strip())
    try:
        return os.path.dirname(os.path.abspath(__file__))   # 首选: 脚本自身所在目录
    except NameError:
        pass
    d = _dir_from_registry()
    if d:
        return d
    return os.path.abspath(os.getcwd())                    # 最后兜底: 当前工作目录


OUT_DIR = _resolve_out_dir()
CSV_PATH = os.path.join(OUT_DIR, 'propeller_params.csv')
LOG_PATH = os.path.join(OUT_DIR, 'propeller_build.log')

CM = 0.1   # mm -> cm (Fusion 内部长度单位是 cm)

# 默认参数(CSV 没写/读不到时兜底)
DEFAULTS = {
    'DIAMETER_MM': 254.0,     # 桨直径 mm
    'PITCH_MM': 177.8,        # 几何螺距 mm
    'PITCH_RATIO': '',        # 可选: 填了则 螺距 = PITCH_RATIO × 直径 (优先于 PITCH_MM)
    'BLADE_COUNT': 2,         # 桨叶数
    'HUB_RADIUS': 16.0,       # 轮毂半径 mm
    'HUB_LENGTH': 28.0,       # 轮毂轴向长度 mm
    'AIRFOIL_M': 0.04,        # NACA 4位翼型最大弯度 (0~0.09)
    'AIRFOIL_P': 0.40,        # 最大弯度位置 (0~1)
    'PTS_PER_SIDE': 26,       # 翼型每面采样点数
    'USE_SPLINE': 1,          # 翼型轮廓: 1=拟合样条(光滑); 0=直线段拼接(旧方式)
    'SCALE_CHORD_WITH_DIAMETER': 1,  # 1=站位表弦长按 直径/254 等比缩放; 0=直接用表内mm值
    'OUT_NAME': '',           # 输出文件名(不含后缀), 留空=自动命名
}

# 默认半径站位: (r/R, 弦长mm, 相对厚度 t/c)
STATIONS_DEFAULT = [
    (0.12, 18.0, 0.15),
    (0.20, 24.0, 0.14),
    (0.35, 30.0, 0.12),
    (0.50, 33.0, 0.11),
    (0.65, 33.0, 0.10),
    (0.80, 27.0, 0.09),
    (0.92, 18.0, 0.08),
    (1.00,  9.0, 0.08),
]

TEMPLATE_CSV = '''# 螺旋桨参数模板 —— 改"值"列即可生成不同尺寸的螺旋桨
# 长度单位 mm; 相对量无量纲。改完保存, 在 Fusion 里运行 PropellerBuilder 脚本
参数,值,说明
DIAMETER_MM,254,桨直径(mm)
PITCH_MM,177.8,几何螺距(mm); 当前=0.7×254
PITCH_RATIO,,可选: 填了则 螺距=PITCH_RATIO×直径(优先于PITCH_MM), 如 0.7
BLADE_COUNT,2,桨叶数(2/3/4...)
HUB_RADIUS,16,轮毂半径(mm)
HUB_LENGTH,28,轮毂轴向长度(mm)
AIRFOIL_M,0.04,NACA4位翼型最大弯度(0~0.09)
AIRFOIL_P,0.40,最大弯度位置(0~1)
PTS_PER_SIDE,26,翼型每面采样点数(越大越光滑越慢)
USE_SPLINE,1,翼型轮廓: 1=拟合样条(光滑推荐); 0=直线段拼接(旧方式)
SCALE_CHORD_WITH_DIAMETER,1,弦长换算: 1=站位表弦长按 直径/254 等比缩放(整桨等比放大); 0=直接用表内mm值
OUT_NAME,,输出文件名(不含后缀); 留空=自动命名 Propeller_D直径_P螺距_叶数B

# ---- 半径站位表: 沿半径从根到梢的截面分布 ----
# 行数可增减(至少4行), r/R 从 0 到 1 递增; 弦长(mm); 相对厚度(t/c=厚度/弦长)
r/R,弦长(mm),相对厚度(t/c)
0.12,18.0,0.15
0.20,24.0,0.14
0.35,30.0,0.12
0.50,33.0,0.11
0.65,33.0,0.10
0.80,27.0,0.09
0.92,18.0,0.08
1.00,9.0,0.08
'''


def log(msg):
    try:
        with open(LOG_PATH, 'a', encoding='utf-8') as f:
            f.write(str(msg) + '\n')
    except Exception:
        pass


def read_csv_rows(path):
    """读 CSV(兼容 Excel 的 UTF-8 BOM 和 GBK 编码)"""
    for enc in ('utf-8-sig', 'gbk', 'utf-8'):
        try:
            with open(path, 'r', encoding=enc, newline='') as f:
                return list(csv.reader(f))
        except UnicodeDecodeError:
            continue
    raise RuntimeError('CSV 编码无法识别: %s' % path)


def load_params():
    """从 CSV 读参数 + 站位表; 文件不存在时自动生成模板"""
    p = dict(DEFAULTS)
    stations = list(STATIONS_DEFAULT)
    if not os.path.exists(CSV_PATH):
        with open(CSV_PATH, 'w', encoding='utf-8-sig', newline='') as f:
            f.write(TEMPLATE_CSV)
        return p, stations

    rows = read_csv_rows(CSV_PATH)
    st = []
    for row in rows:
        if not row:
            continue
        first = row[0].strip()
        if not first or first.startswith('#'):
            continue
        low = first.lower()
        if low in ('参数', '参数名', 'name', 'key', 'r/r', 'r_r', 'rr'):
            continue   # 表头行
        # 尝试按站位行解析(3 个数字)
        if len(row) >= 3:
            try:
                rr = float(first)
                chord = float(row[1])
                tc = float(row[2])
                st.append((rr, chord, tc))
                continue
            except ValueError:
                pass
        # 键值行
        k = first.upper()
        if k in p:
            p[k] = row[1].strip() if len(row) > 1 else ''

    # 类型整理
    p['DIAMETER_MM'] = float(p['DIAMETER_MM'])
    p['PITCH_MM'] = float(p['PITCH_MM'])
    p['BLADE_COUNT'] = max(1, int(float(p['BLADE_COUNT'])))
    p['HUB_RADIUS'] = float(p['HUB_RADIUS'])
    p['HUB_LENGTH'] = float(p['HUB_LENGTH'])
    p['AIRFOIL_M'] = float(p['AIRFOIL_M'])
    p['AIRFOIL_P'] = float(p['AIRFOIL_P'])
    p['PTS_PER_SIDE'] = max(8, int(float(p['PTS_PER_SIDE'])))
    p['USE_SPLINE'] = int(float(p.get('USE_SPLINE', 1) or 1))
    p['SCALE_CHORD_WITH_DIAMETER'] = int(float(p.get('SCALE_CHORD_WITH_DIAMETER', 1)))
    # PITCH_RATIO 优先
    pr = str(p.get('PITCH_RATIO', '')).strip()
    if pr:
        p['PITCH_MM'] = float(pr) * p['DIAMETER_MM']

    if len(st) >= 4:
        stations = sorted(st, key=lambda x: x[0])
    return p, stations


def naca4(m, p, t, n):
    """NACA 4位翼型闭合轮廓点(弦向0..1, 厚度/弯度相对弦长)"""
    upper, lower = [], []
    for i in range(n):
        beta = math.pi * i / (n - 1)
        x = (1.0 - math.cos(beta)) / 2.0
        yt = 5.0 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x*x
                        + 0.2843 * x**3 - 0.1036 * x**4)
        if x < p:
            yc = m / (p*p) * (2.0*p*x - x*x)
            dyc = 2.0*m / (p*p) * (p - x)
        else:
            yc = m / ((1.0-p)**2) * ((1.0-2.0*p) + 2.0*p*x - x*x)
            dyc = 2.0*m / ((1.0-p)**2) * (p - x)
        th = math.atan(dyc)
        upper.append((x - yt*math.sin(th), yc + yt*math.cos(th)))
        lower.append((x + yt*math.sin(th), yc - yt*math.cos(th)))
    return upper + list(reversed(lower))


def section_yz(r_mm, chord_mm, t, n, pitch_mm, am, ap):
    """截面在 切向(Y)-轴向(Z) 平面内的坐标(mm), 已按几何螺距角 beta 扭转
    返回 (上表面点列, 下表面点列, 扭角deg), 两个点列首尾相接成闭合翼型"""
    beta = math.atan(pitch_mm / (2.0 * math.pi * r_mm))
    cb, sb = math.cos(beta), math.sin(beta)
    prof = naca4(am, ap, t, n)      # 上表面 LE->TE (n点) + 下表面 TE->LE (n点)
    upper_raw = prof[:n]
    lower_raw = prof[n:][::-1]      # 翻回 LE->TE, 便于统一方向
    xref = 0.30   # 30%弦长点对准半径基准线

    def tf(raw):
        out = []
        for (xc, yt) in raw:
            s = (xc - xref) * chord_mm
            h = yt * chord_mm
            out.append((s * cb - h * sb, s * sb + h * cb))
        return out

    return tf(upper_raw), tf(lower_raw), math.degrees(beta)


def run(context):
    ui = None
    try:
        with open(LOG_PATH, 'w', encoding='utf-8') as f:
            f.write('=== 螺旋桨建模开始 ===\n')
        log('脚本目录: %s' % os.path.realpath(OUT_DIR))
        log('CSV: %s' % CSV_PATH)
        P, STATIONS = load_params()
        D = P['DIAMETER_MM']
        PITCH = P['PITCH_MM']
        BLADES = P['BLADE_COUNT']
        HUB_R = P['HUB_RADIUS']
        HUB_L = P['HUB_LENGTH']
        AM = P['AIRFOIL_M']
        AP = P['AIRFOIL_P']
        NPT = P['PTS_PER_SIDE']
        # 弦长相对直径等比缩放(基线 254mm): 只改直径就能整桨等比放大
        chord_scale = (D / 254.0) if P.get('SCALE_CHORD_WITH_DIAMETER', 1) else 1.0
        STATIONS = [(rr, c * chord_scale, t) for (rr, c, t) in STATIONS]
        if abs(chord_scale - 1.0) > 1e-9:
            log('弦长等比缩放系数 = %.3f' % chord_scale)
        name = str(P.get('OUT_NAME', '')).strip()
        if not name:
            name = 'Propeller_D%d_P%d_%dB' % (round(D), round(PITCH), BLADES)
        f3d_path = os.path.join(OUT_DIR, name + '.f3d')
        step_path = os.path.join(OUT_DIR, name + '.step')
        stl_path = os.path.join(OUT_DIR, name + '.stl')
        log('参数: D=%.1fmm P=%.1fmm 叶数=%d 轮毂R=%.1f L=%.1f 弯度=%.2f 位置=%.2f 采样=%d'
            % (D, PITCH, BLADES, HUB_R, HUB_L, AM, AP, NPT))
        log('站位: %d 个, 输出名=%s' % (len(STATIONS), name))

        app = adsk.core.Application.get()
        ui = app.userInterface
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        R = D / 2.0
        log('ok: 文档已创建, R=%.2fmm' % R)

        # 防脱保护: 叶根第一站位必须落在轮毂半径内, 否则叶根悬空无法与轮毂合并
        first_r = STATIONS[0][0] * R
        if first_r >= HUB_R:
            new_r = HUB_R * 0.85
            STATIONS[0] = (new_r / R, STATIONS[0][1], STATIONS[0][2])
            log('warn: 首个站位 r=%.1f >= 轮毂半径 %.1f, 已自动收到 %.1fmm 保证叶根嵌入轮毂'
                % (first_r, HUB_R, new_r))

        # ---- 1. 各半径站: 构造平面 + 翼型截面草图 ----
        USE_SPLINE = P['USE_SPLINE']
        log('轮廓类型: %s' % ('拟合样条(光滑)' if USE_SPLINE else '直线段拼接'))
        section_sketches = []
        for (rr, chord, t) in STATIONS:
            r = rr * R
            up_yz, lo_yz, beta_deg = section_yz(r, chord, t, NPT, PITCH, AM, AP)

            cpi = root.constructionPlanes.createInput()
            cpi.setByOffset(root.yZConstructionPlane,
                            adsk.core.ValueInput.createByReal(r * CM))
            cp = root.constructionPlanes.add(cpi)
            sk = root.sketches.add(cp)

            # 求该草图平面的世界坐标 -> 草图2D坐标 的线性映射
            og = cp.geometry.origin
            wx = og.x
            p0 = sk.modelToSketchSpace(adsk.core.Point3D.create(wx, 0, 0))
            py = sk.modelToSketchSpace(adsk.core.Point3D.create(wx, 1.0, 0))
            pz = sk.modelToSketchSpace(adsk.core.Point3D.create(wx, 0, 1.0))
            vyx, vyy = py.x - p0.x, py.y - p0.y
            vzx, vzy = pz.x - p0.x, pz.y - p0.y

            def to_sketch(pts_yz):
                res = []
                for (ymm, zmm) in pts_yz:
                    yc, zc = ymm * CM, zmm * CM
                    res.append(adsk.core.Point3D.create(
                        p0.x + yc * vyx + zc * vzx,
                        p0.y + yc * vyy + zc * vzy, 0.0))
                return res

            up2 = to_sketch(up_yz)
            lo2 = to_sketch(lo_yz)
            curves = sk.sketchCurves
            if USE_SPLINE:
                # 上下表面各一条拟合样条, LE/TE 端点重合 -> 自动围成闭合翼型轮廓
                for pts in (up2, lo2):
                    oc = adsk.core.ObjectCollection.create()
                    for pt in pts:
                        oc.add(pt)
                    curves.sketchFittedSplines.add(oc)
            else:
                # 旧方式: 直线段依次连接成闭合多边形
                pts2 = up2 + lo2[::-1][1:-1]
                lines = curves.sketchLines
                for i in range(len(pts2) - 1):
                    lines.addByTwoPoints(pts2[i], pts2[i + 1])
                lines.addByTwoPoints(pts2[-1], pts2[0])
            section_sketches.append(sk)
            log('截面 rr=%.2f r=%.1f 弦长=%.1f 扭角=%.1fdeg profile数=%d 样条数=%d'
                % (rr, r, chord, beta_deg, sk.profiles.count,
                   sk.sketchCurves.sketchFittedSplines.count))
            if sk.profiles.count < 1:
                raise RuntimeError('截面 rr=%.2f 未形成闭合轮廓, 无法放样' % rr)

        # ---- 2. 放样成单个叶片 ----
        lofts = root.features.loftFeatures
        loft_input = lofts.createInput(adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        for sk in section_sketches:
            loft_input.loftSections.add(sk.profiles[0])
        loft = lofts.add(loft_input)
        log('ok: 叶片放样完成')

        blade_body = None
        try:
            blade_body = loft.bodies[0]
            log('ok: 取得叶片实体')
        except Exception as e:
            log('warn: loft.bodies 直取失败: %s' % str(e))

        # ---- 3. 圆周阵列 ----
        pattern = None
        if blade_body:
            try:
                patterns = root.features.circularPatternFeatures
                ents = adsk.core.ObjectCollection.create()
                ents.add(blade_body)
                pat_input = patterns.createInput(ents, root.zConstructionAxis)
                pat_input.quantity = adsk.core.ValueInput.createByReal(float(BLADES))
                pat_input.totalAngle = adsk.core.ValueInput.createByString('360 deg')
                pattern = patterns.add(pat_input)
                log('ok: 圆周阵列完成 %d 叶' % BLADES)
            except Exception as e:
                log('warn: 阵列失败: %s' % str(e))

        # ---- 4. 轮毂圆柱 ----
        hub_sk = root.sketches.add(root.xYConstructionPlane)
        hub_sk.sketchCurves.sketchCircles.addByCenterRadius(
            adsk.core.Point3D.create(0, 0, 0), HUB_R * CM)
        hub_prof = hub_sk.profiles[0]
        ex_input = root.features.extrudeFeatures.createInput(
            hub_prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ex_input.setSymmetricExtent(adsk.core.ValueInput.createByReal(HUB_L * CM), True)
        hub = root.features.extrudeFeatures.add(ex_input)
        hub_body = None
        try:
            hub_body = hub.bodies[0]
        except Exception:
            pass
        log('ok: 轮毂完成')

        # ---- 5. 合并为单一实体 ----
        try:
            tools = adsk.core.ObjectCollection.create()
            if pattern:
                try:
                    for i in range(pattern.bodies.count):
                        tools.add(pattern.bodies[i])
                except Exception:
                    tools.add(blade_body)
            elif blade_body:
                tools.add(blade_body)
            if hub_body and tools.count > 0:
                combine = root.features.combineFeatures
                cin = combine.createInput(hub_body, tools)
                cin.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
                combine.add(cin)
                log('ok: 合并完成, 工具实体数=%d' % tools.count)
            else:
                log('warn: 跳过合并(hub或叶片实体缺失)')
        except Exception as e:
            log('warn: 合并异常: %s' % str(e))

        n_bodies = root.bRepBodies.count
        log('最终实体数 = %d' % n_bodies)
        if n_bodies > 1:
            log('warn: 合并后仍有 %d 个实体 -> 叶根与轮毂可能没相交, 请检查 HUB_RADIUS 是否大于 首站 r/R×R' % n_bodies)

        # ---- 5.5 隐藏所有草图与构造平面(只影响显示, 不影响模型) ----
        # 说明: 那些"多余的曲线"其实是 8 个半径站的翼型截面草图(放样截面),
        #       不是扫掠/放样的轨道; 建完隐藏掉, 视口里就只剩桨叶和轮毂。
        try:
            n_sk = 0
            for i in range(root.sketches.count):
                try:
                    root.sketches[i].isVisible = False
                    n_sk += 1
                except Exception:
                    pass
            n_cp = 0
            for i in range(root.constructionPlanes.count):
                try:
                    root.constructionPlanes[i].isVisible = False
                    n_cp += 1
                except Exception:
                    pass
            log('ok: 已隐藏草图 %d 个, 构造平面 %d 个' % (n_sk, n_cp))
        except Exception as e:
            log('warn: 隐藏草图失败: %s' % str(e))

        # ---- 6. 保存与导出 ----
        try:
            em = design.exportManager
            em.execute(em.createFusionArchiveExportOptions(f3d_path))
            log('ok: F3D 已导出: %s' % f3d_path)
        except Exception as e:
            log('warn: F3D 导出失败: %s' % str(e))

        try:
            em = design.exportManager
            em.execute(em.createSTEPExportOptions(step_path, root))
            log('ok: STEP 已导出: %s' % step_path)
        except Exception as e:
            log('warn: STEP 导出失败: %s' % str(e))

        try:
            em = design.exportManager
            em.execute(em.createSTLExportOptions(root, stl_path))
            log('ok: STL 已导出: %s' % stl_path)
        except Exception as e:
            log('warn: STL 导出失败: %s' % str(e))

        log('=== 建模成功 ===')
        if ui:
            ui.messageBox('螺旋桨建模完成!\n直径%.0fmm / %d叶 / 螺距%.1fmm\n实体数: %d\n输出: %s.*'
                          % (D, BLADES, PITCH, n_bodies, name))
    except Exception:
        err = traceback.format_exc()
        log('!!! 建模失败 !!!\n' + err)
        if ui:
            ui.messageBox('建模失败, 详情见 propeller_build.log:\n' + err)
