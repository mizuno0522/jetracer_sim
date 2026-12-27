#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unity の車体 (CarModel*.cs) を読み、同じ形と塗り分けを Python で作る。preview_circuit.py から使う。

断面の表・塗り分け (Paint〜)・部品 (Build〜) は、C# のソースをその場で Python に直して実行する。
写しを持たないので、CarModel*.cs の数値や塗り分けを変えても、ここは直さなくてよい。
読める C# は、いま使っている書き方だけ (if / else・for・foreach・宣言・代入・ローカル関数・三項演算子・out)。知らない書き方は止まって知らせる。
手で合わせるもの: Shell の曲面の式 (CarModel.Shell.cs の class Shell) と、下の In・Oval・Mix・Outlined・Decal、ホイールの色と 787B の前輪の覆い (RIM・faces)。
省くもの: 翼の上の文字、タイヤの溝、センサマスト。
"""
import glob
import io
import math
import os
import re

import numpy as np
from PIL import Image

UNITY = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'unity', 'MinicarSim', 'Assets', 'Minicar')
STYLES = ('Rx7', 'Roadster', 'B787', 'Ae86')
RIM = {'Rx7': (230, 230, 227), 'Roadster': (12, 12, 13), 'B787': (184, 153, 82), 'Ae86': (13, 13, 14)}      # CarModel.cs の wrim


# ------------------------------------------------------------ C# → Python
TOKEN = re.compile(r'"[^"]*"|\d+(?:\.\d+)?f?|[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*|\.[A-Za-z_]\w*|=>|[=!<>+\-*/]=|&&|\|\||\+\+|\S')
CLOSE = {'(': ')', '[': ']', '{': '}'}
WORD = {'&&': 'and', '||': 'or', '!': 'not', 'true': 'True', 'false': 'False', 'null': 'None'}


def parse(src):
    """字句の列。かっこは (開き, 中身) の入れ子にする"""
    stack = [[]]
    for t in TOKEN.findall(re.sub(r'//[^\n]*', '', src)):
        if t in CLOSE:
            stack.append([])
            stack[-2].append((t, stack[-1]))
        elif t in CLOSE.values():
            stack.pop()
        else:
            stack[-1].append(t)
    return stack[0]


def split(nodes, sep):
    out = [[]]
    for n in nodes:
        if n == sep:
            out.append([])
        else:
            out[-1].append(n)
    return [p for p in out if p]


def expr(nodes, outs):
    """式。out で受け取る変数の名前は outs に足す"""
    if '?' in nodes:
        q = nodes.index('?')
        depth = 0
        for c in range(q + 1, len(nodes)):
            depth += {'?': 1, ':': -1}.get(nodes[c], 0) if isinstance(nodes[c], str) else 0
            if depth < 0:
                break
        return f'({expr(nodes[q + 1:c], outs)} if {expr(nodes[:q], outs)} else {expr(nodes[c + 1:], outs)})'
    s = []
    i = 0
    while i < len(nodes):
        n = nodes[i]
        i += 1
        if isinstance(n, tuple):
            o, body = n
            if o == '(' and body in (['float'], ['int'], ['byte']):
                raise SyntaxError('型の変換 (cast) には対応していない')
            if o == '{' and s and s[-1] == ')':              # new X(…) { A = …, B = … }
                s.append('.init(' + ', '.join(f'{p[0]}={expr(p[2:], outs)}' for p in split(body, ',')) + ')')
                continue
            args = []
            for p in split(body, ','):
                if p[0] == 'out':
                    outs.append(p[-1])
                else:
                    args.append(expr(p, outs))
            a, b = ('[', ']') if o == '{' else (o, CLOSE[o])
            s += [a, ', '.join(args), b]
        elif n == 'new':
            if isinstance(nodes[i], tuple):                  # new[] { … }
                i += 1
        elif n in WORD:
            s.append(f' {WORD[n]} ')
        elif re.fullmatch(r'\d+(\.\d+)?f', n):
            s.append(repr(float(n[:-1])))
        elif n in ('=', '=>', ';', 'is', 'as', 'switch'):
            raise SyntaxError(f'式の中の {n} には対応していない')
        else:
            s.append(n)
    return ''.join(s)


def statement(nodes, i, ind, ret, code):
    """文を 1 つ直して code に足し、次の位置を返す"""
    pad = '    ' * ind
    n = nodes[i]
    if isinstance(n, tuple):
        block(n[1], ind, ret, code)
        return i + 1
    if n in ('if', 'for', 'foreach'):
        h = nodes[i + 1][1]
        outs = []
        if n == 'if':
            head = f'if {expr(h, outs)}:'
        elif n == 'foreach':
            head = f'for {h[1]} in {expr(h[3:], outs)}:'
        else:
            a, b, c = split(h, ';')
            if b[1] != '<' or c != [a[1], '++']:
                raise SyntaxError('for は「i = 初め; i < 終わり; i++」だけに対応')
            head = f'for {a[1]} in range({expr(a[3:], outs)}, {expr(b[2:], outs)}):'
        if outs:
            raise SyntaxError('条件の中の out には対応していない')
        code.append(pad + head)
        i = statement(nodes, i + 2, ind + 1, ret, code)
        if n == 'if' and i < len(nodes) and nodes[i] == 'else':
            code.append(pad + 'else:')
            i = statement(nodes, i + 1, ind + 1, ret, code)
        return i
    if n == 'void':                                          # ローカル関数 (外の変数を書き換える)
        body = []
        block(nodes[i + 3][1], ind + 1, '', body)
        par = [p[-1] for p in split(nodes[i + 2][1], ',')]
        free = sorted({m.group(1) for l in body for m in [re.match(r'\s*(\w+) [-+*/]?= ', l)] if m} - set(par))
        code.append(f'{pad}def {nodes[i + 1]}({", ".join(par)}):')
        if free:
            code.append(f'{pad}    nonlocal {", ".join(free)}')
        code += body
        return i + 4
    e = nodes.index(';', i)
    st = nodes[i:e]
    if not st:
        code.append(pad + 'pass')
    elif st[0] == 'return':
        if len(st) > 1:
            raise SyntaxError('値を返す return には対応していない')
        code.append(f'{pad}return {ret}'.rstrip())
    elif st[0] in ('continue', 'break'):
        code.append(pad + st[0])
    else:
        if st[0] == 'const':
            st = st[1:]
        decl = len(st) > 1 and isinstance(st[1], str) and re.fullmatch(r'[A-Za-z_]\w*', st[1])
        for p in split(st[1:], ',') if decl else [st]:
            outs = []
            if len(p) == 1 and decl:
                continue
            k = next((k for k, t in enumerate(p) if t in ('=', '+=', '-=', '*=', '/=')), None)
            if k is None:
                code.append(pad + expr(p, outs))
                continue
            rhs = expr(p[k + 1:], outs)
            code.append(f'{pad}{", ".join([expr(p[:k], [])] + outs)} {p[k]} {rhs}')
    return e + 1


def block(nodes, ind, ret, code):
    i, n0 = 0, len(code)
    while i < len(nodes):
        i = statement(nodes, i, ind, ret, code)
    if len(code) == n0:
        code.append('    ' * ind + 'pass')


# ------------------------------------------------------------ Unity の代わり
class Mathf:
    PI = math.pi
    Abs, Sqrt, Pow, Cos, Sin, Min, Max = abs, math.sqrt, math.pow, math.cos, math.sin, min, max
    Repeat = staticmethod(lambda t, n: t - math.floor(t / n) * n)
    Clamp01 = staticmethod(lambda v: min(1.0, max(0.0, v)))
    Lerp = staticmethod(lambda a, b, t: a + (b - a) * min(1.0, max(0.0, t)))


class Quaternion:
    @staticmethod
    def Euler(x, y, z):                                      # Unity の順 (z → x → y)
        (cx, sx), (cy, sy), (cz, sz) = ((math.cos(math.radians(a)), math.sin(math.radians(a))) for a in (x, y, z))
        return (np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
                @ np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]))


class PrimitiveType:
    Cube, Sphere, Cylinder, Quad = 'Cube', 'Sphere', 'Cylinder', 'Quad'


class ProcTex:
    MakeFade = staticmethod(lambda m: None)


class Mat:
    """材質: 色 (0〜255 と不透明度)・滑らかさ・金属感・クリア層"""

    def __init__(self, rgba, smooth, metal=0.0, coat=False):
        self.rgba, self.smooth, self.metal, self.coat = rgba, smooth, metal, coat


class Prim:
    def __init__(self, kind, mat):
        self.kind, self.mat = kind, mat
        self.localPosition, self.localRotation, self.localScale = np.zeros(3), np.eye(3), np.ones(3)

    def quads(self, cell):
        """面 (N, 4, 3)。大きな面は cell [m] ごとに分ける (描くときの前後の判定のため)"""
        s = np.abs(self.localScale)
        if self.kind in ('Cube', 'Quad'):
            out = []
            for ax, sg in [(a, g) for a in range(3) for g in (-0.5, 0.5)] if self.kind == 'Cube' else [(2, 0.0)]:
                u, v = [a for a in range(3) if a != ax]
                nu, nv = (min(60, max(1, math.ceil(s[a] / cell))) for a in (u, v))
                for i in range(nu):
                    for j in range(nv):
                        q = np.full((4, 3), sg)
                        q[:, u] = np.array([i, i + 1, i + 1, i]) / nu - 0.5
                        q[:, v] = np.array([j, j, j + 1, j + 1]) / nv - 0.5
                        out.append(q)
            q = np.array(out)
        else:
            n = 16
            prof = ([(0.5 * math.sin(math.pi * j / 8), -0.5 * math.cos(math.pi * j / 8)) for j in range(9)] if self.kind == 'Sphere'
                    else [(0, -1), (0.5, -1), (0.5, 1), (0, 1)])
            P = np.array([[(r * math.cos(2 * math.pi * i / n), y, r * math.sin(2 * math.pi * i / n)) for i in range(n + 1)] for r, y in prof])
            q = np.stack([P[:-1, :-1], P[1:, :-1], P[1:, 1:], P[:-1, 1:]], 2).reshape(-1, 4, 3)
        return (q * self.localScale) @ self.localRotation.T + self.localPosition


_decals = {}


def Decal(name, u, v):
    if name not in _decals:
        f = os.path.join(UNITY, 'Resources', 'CarText', name + '.bytes')
        _decals[name] = np.asarray(Image.open(io.BytesIO(open(f, 'rb').read())).convert('RGB'))[::-1, :, 0].astype(float) if os.path.exists(f) else None
    d = _decals[name]
    if d is None or not (0 < u < 1 and 0 < v < 1):
        return 0.0
    h, w = d.shape
    x, y = u * (w - 1), v * (h - 1)
    i, j = min(w - 2, int(x)), min(h - 2, int(y))
    x, y = x - i, y - j
    return ((d[j, i] * (1 - x) + d[j, i + 1] * x) * (1 - y) + (d[j + 1, i] * (1 - x) + d[j + 1, i + 1] * x) * y) / 255


def Outlined(n, u, v, du, dv):
    a = Decal(n, u, v)
    return max([a] + [Decal(n, u + du * math.cos(k * math.pi / 4), v + dv * math.sin(k * math.pi / 4)) for k in range(8)]), a


def Mix(a, b, t):
    t = min(1.0, max(0.0, t))
    return tuple(p + (q - p) * t for p, q in zip(a, b))


# ------------------------------------------------------------ CarModel.Shell と同じ曲面
class Shell:
    """断面 = 制御点 9 個の 2 次 B スプライン、前後は単調な 3 次補間、端は丸く閉じる (実車の m)"""
    K = 12

    def __init__(self, secs, scale, axles, arch_r, arch_y, well_x):
        self.S, self.scale, self.axles, self.arch_r, self.arch_y, self.well_x = np.array(secs), scale, axles, arch_r, arch_y, well_x
        self.WidthGain, self.Sharp = 1.0, [1.0] * 7
        S = self.S
        d = (S[1:, 1:] - S[:-1, 1:]) / (S[1:, :1] - S[:-1, :1])
        T = np.zeros((len(S), S.shape[1] - 1))
        T[0], T[-1] = d[0], d[-1]
        for k in range(1, len(S) - 1):
            ok = d[k - 1] * d[k] > 0
            T[k] = np.where(ok, 2 * d[k - 1] * d[k] / np.where(ok, d[k - 1] + d[k], 1), 0)
        self.T = T

    def init(self, **kw):
        for k, v in kw.items():
            if not hasattr(self, k):
                raise AttributeError(f'Shell の {k} は、ここではまだ扱っていない')
            setattr(self, k, v)
        return self

    def controls(self, z, f):
        S, T = self.S, self.T
        z = min(max(z, S[0, 0]), S[-1, 0])
        k = 0
        while k < len(S) - 2 and z > S[k + 1, 0]:
            k += 1
        h = S[k + 1, 0] - S[k, 0]
        t = (z - S[k, 0]) / h
        yb, wb, w2, y2, w3, y3, w4, y4, w5, y5, w6, y6, y7 = (
            (2 * t ** 3 - 3 * t ** 2 + 1) * S[k, 1:] + (t ** 3 - 2 * t ** 2 + t) * h * T[k]
            + (-2 * t ** 3 + 3 * t ** 2) * S[k + 1, 1:] + (t ** 3 - t ** 2) * h * T[k + 1])
        c = np.array([[0, yb], [wb * 0.6, yb], [wb, yb], [w2, y2], [w3, y3], [w4, y4], [w5, y5], [w6, y6], [0, y7]])
        if f < 1:
            mid = np.array([0, (c[0, 1] + c[8, 1]) / 2])
            c = mid + (c - mid) * f
        c[:, 0] *= self.WidthGain
        return c

    def profile(self, c):
        K = self.K
        p = []
        for s in range(7):
            b = c[s + 1]
            a = c[0] if s == 0 else (c[s] + b) / 2
            e = c[8] if s == 6 else (b + c[s + 2]) / 2
            sh = self.Sharp[s]
            a1, e1 = b + (a - b) * sh, b + (e - b) * sh
            for i in range(K):
                t = i / K
                if sh < 0.999:                               # 前 1/3 は平ら、中の 1/3 で曲がり、後ろの 1/3 は平ら
                    if t < 1 / 3:
                        p.append(a + (a1 - a) * t * 3)
                        continue
                    if t > 2 / 3:
                        p.append(e1 + (e - e1) * (t * 3 - 2))
                        continue
                    t = t * 3 - 1
                p.append((1 - t) ** 2 * a1 + 2 * (1 - t) * t * b + t * t * e1)
        return np.array(p + [c[8]])

    @staticmethod
    def _resample(src, n):
        cum = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(src, axis=0), axis=1))])
        d = np.linspace(0, cum[-1], n)
        return np.stack([np.interp(d, cum, src[:, 0]), np.interp(d, cum, src[:, 1])], 1)

    def section(self, z, f):
        """半断面の点と、ホイールハウスの中の点の数 (0 = アーチの外)"""
        K = self.K
        c = self.controls(z, f)
        p = self.profile(c)
        za = [a for a in self.axles if abs(z - a) < self.arch_r]
        if f < 1 or not za:
            return p, 0
        ya = min(self.arch_y + math.sqrt(self.arch_r ** 2 - (z - za[0]) ** 2), c[5, 1] - 0.06)
        i1 = 2 * K
        while i1 < 5 * K and p[i1, 1] < ya:
            i1 += 1
        if i1 <= 2 * K:
            return p, 0
        a, b = p[i1 - 1], p[i1]
        L = a + (b - a) * min(1, max(0, (ya - a[1]) / max(1e-5, b[1] - a[1])))
        lip = 3 * K
        up = np.vstack([L[None], p[i1:5 * K + 1]])
        well = np.array([p[0], [self.well_x - 0.03, p[0, 1]], [self.well_x, ya + 0.03], [L[0] - 0.03, ya + 0.03], L])
        p[lip:5 * K + 1] = self._resample(up, 5 * K - lip + 1)
        p[0:lip + 1] = self._resample(well, lip + 1)
        return p, lip

    def rings(self):
        z0, z1 = self.S[0, 0], self.S[-1, 0]
        zs = list(np.arange(z0, z1, 0.03)) + [z1] + list(self.S[:, 0])
        for za in self.axles:
            zs += [za + self.arch_r * 0.999 * math.cos(math.pi * i / 20) for i in range(21)] + [za - self.arch_r * 1.001, za + self.arch_r * 1.001]
        end = list(zip((0.010, 0.021, 0.031, 0.038, 0.040), (0.95, 0.84, 0.66, 0.40, 0.0)))
        out = [(z0, z0 - d, f) for d, f in end[::-1]]
        prev = -1e9
        for z in sorted(zs):
            if z0 <= z <= z1 and z - prev >= 0.0005:
                out.append((z, z, 1.0))
                prev = z
        return out + [(z1, z1 + d, f) for d, f in end]


# ------------------------------------------------------------ 車を組み立てる
def function(src, name, ret, env):
    """static void / void の関数 1 つを Python の関数にして env に置く"""
    m = re.search(r'\bvoid %s\(([^)]*)\)\s*\{' % name, src)
    if not m:
        raise ValueError(f'CarModel*.cs に {name} が見つからない')
    d, e = 1, m.end()
    while d:
        d += {'{': 1, '}': -1}.get(src[e], 0)
        e += 1
    par = [p.split()[-1] for p in m.group(1).split(',') if not p.strip().startswith('out ')]
    code = [f'def {name}({", ".join(par)}):']
    try:
        block(parse(src[m.end():e - 1]), 1, ret, code)
        exec(compile('\n'.join(code + [f'    return {ret}'.rstrip()]), f'<{name}>', 'exec'), env)
    except (SyntaxError, ValueError, IndexError) as x:
        raise ValueError(f'CarModel*.cs の {name} を読めない ({x})。tools/cs_car.py の対応する書き方を足す') from x


class Car:
    """length = 模型の全長 [m]。faces() = 面 (N, 4, 3)・色 (N, 4: 0〜1 と不透明度)・滑らかさ・金属感・クリア層。
    座標は模型の m (x 右・y 上・z 前、後軸の真下が原点)。面の点の並びは、外から見てそろえてある"""

    def __init__(self, style):
        if style not in STYLES:
            raise ValueError(f'車は {STYLES} から選ぶ: {style}')
        self.style = style
        src = ''.join(open(f, encoding='utf-8').read() + '\n' for f in sorted(glob.glob(os.path.join(UNITY, 'Scripts', 'CarModel*.cs'))))
        env = {'Mathf': Mathf, 'Quaternion': Quaternion, 'PrimitiveType': PrimitiveType, 'ProcTex': ProcTex, 'Shell': Shell,
               'Decal': Decal, 'Outlined': Outlined, 'Mix': Mix, 'St': lambda *a: list(a),
               'In': lambda v, a, b: a <= v <= b,
               'Oval': lambda dx, dy, a, b, n: (abs(dx / a) ** n + abs(dy / b) ** n) ** (1 / n),
               'Color32': lambda *a: a, 'Color': lambda r, g, b, a=1.0: (r * 255, g * 255, b * 255, a * 255),
               'Vector3': lambda *a: np.array(a, float)}
        for m in re.finditer(r'^        const float (k\w+Scale) = ([^;]+);', src, re.M):
            env[m.group(1)] = eval(expr(parse(m.group(2)), []))
        for m in re.finditer(r'static readonly float\[\](?:\[\])? (\w+) =\s*(\{.*?\});', src, re.S):
            env[m.group(1)] = eval(expr(parse(m.group(2)), []), env)
        dims = dict(re.findall(r'case CarStyle\.(\w+): (k = \w+; tireR = [^}]*?) break;', src))
        m = re.search(r'default: (k = \w+; tireR = [^}]*?) break;', src)
        dims.setdefault('Rx7', m.group(1))
        d = {a: v for a, v in re.findall(r'(\w+) = ([\w.]+);', dims[style])}
        k = self.k = env[d['k']]
        self.tire_r, self.tire_w, side = (float(d[n].rstrip('f')) * k for n in ('tireR', 'tireW', 'side'))
        self.half_track = side - 0.01 * k - self.tire_w / 2
        env['TireRadius'] = self.tire_r
        m = re.search(r'case CarStyle\.%s: return ([\d.]+)f \* k' % style, src)
        self.length = float(m.group(1)) * k

        self.parts, self.shell = [], None

        def prim(kind, name, parent, mat):
            self.parts.append(Prim(kind, mat))
            return self.parts[-1]

        def cube(name, parent, pos, size, mat, pitch=0.0):
            p = prim('Cube', name, parent, mat)
            p.localPosition, p.localScale, p.localRotation = pos, size, Quaternion.Euler(pitch, 0, 0)
            return p

        def add_shell(hull, shell, paint, lit):
            self.shell, self.paint = shell, paint

        def coat(m):
            m.coat = True
            return m
        env.update(Prim=prim, Cube=cube, AddShell=add_shell, Paint=coat, Mat=Mat, WingLabel=lambda lit: None)
        paint = {'Rx7': 'PaintRx7', 'Roadster': 'PaintNd', 'B787': 'PaintB787', 'Ae86': 'PaintAe86'}[style]
        function(src, paint, '(col, metal, smooth)', env)
        function(src, 'Build' + style, '', env)
        c = env['Color']
        env['Build' + style](None, False, Mat, Mat(c(0.03, 0.03, 0.03), 0.25), Mat(c(0.04, 0.05, 0.07), 0.93), Mat(c(0.95, 0.95, 0.9), 0.9),
                             Mat(c(0.75, 0.05, 0.05), 0.8), Mat(c(0.55, 0.56, 0.58), 0.6, 0.8), None)
        self.parts = [p for p in self.parts if p.mat is not None]            # 翼の上の文字は省く

    def faces(self):
        Q, C, M = [], [], []                                 # 面、色、(滑らかさ, 金属感, クリア層)
        sh, k = self.shell, self.k
        R = [(zp, *sh.section(ze, f)) for ze, zp, f in sh.rings()]
        fine = []                                            # 塗り分けのため、輪の間を 1.5 cm ごとに分ける (形は変わらない)
        for (za, pa, la), (zb, pb, lb) in zip(R[:-1], R[1:]):
            m = math.ceil(max(zb - za, np.linalg.norm(pb - pa, axis=1).max() if la == lb else 0) / 0.015)
            g = [(za + (zb - za) * j / m, pa + (pb - pa) * j / m) for j in range(m + 1)]
            fine += [(*a, la, *b, lb) for a, b in zip(g[:-1], g[1:])]
        for za, pa, la, zb, pb, lb in fine:
            for i in range(7 * sh.K):
                mid = (pa[i] + pa[i + 1] + pb[i] + pb[i + 1]) / 4
                for sx in (1, -1):
                    a, b, c, d = ([sx * p[j, 0] * k, p[j, 1] * k, z * k] for p, j, z in ((pa, i, za), (pa, i + 1, za), (pb, i + 1, zb), (pb, i, zb)))
                    Q.append([a, d, c, b] if sx > 0 else [a, b, c, d])
                    if i < max(la, lb) - 1:                  # ホイールハウスの中
                        col, me, sm = (9, 9, 9), 0.0, 0.1
                    else:
                        col, me, sm = self.paint((za + zb) / 2, sx * mid[0], mid[1], (i + 0.5) / sh.K)
                    C.append((*col[:3], 255))
                    M.append((sm, me, 1.0))
        cell = 0.06 * k
        tire, rim, dark = Mat((13, 13, 13, 255), 0.08), Mat((*RIM[self.style], 255), 0.6, 0.3), Mat((8, 8, 8, 255), 0.2)
        parts = [(p.quads(cell), p.mat, p.localPosition) for p in self.parts]
        wb = sh.axles[1] * k
        for z in (0.0, wb):
            for sx in (-1, 1):
                at = np.array([sx * self.half_track, self.tire_r, z])
                for r, w, mat in ((1.0, 1.0, tire), (0.70, 1.004, dark), (0.16, 1.012, rim)):
                    p = Prim('Cylinder', mat)
                    p.localPosition, p.localRotation = at, Quaternion.Euler(0, 0, 90)
                    p.localScale = np.array([2 * r * self.tire_r, w * self.tire_w / 2, 2 * r * self.tire_r])
                    parts.append((p.quads(cell), mat, at))
                if self.style == 'B787' and z > 0:           # 前輪は円盤の覆い
                    p = Prim('Cylinder', Mat((158, 153, 140, 255), 0.55, 0.5))
                    p.localPosition, p.localRotation = at, Quaternion.Euler(0, 0, 90)
                    p.localScale = np.array([1.36 * self.tire_r, 1.02 * self.tire_w / 2, 1.36 * self.tire_r])
                    parts.append((p.quads(cell), p.mat, at))
                    continue
                for s in range(5):                           # スポーク
                    p = Prim('Cube', rim)
                    p.localRotation = Quaternion.Euler(72 * s, 0, 0)
                    p.localPosition = at + p.localRotation @ np.array([sx * self.tire_w * 0.503, self.tire_r * 0.35, 0])
                    p.localScale = np.array([0.02 * self.tire_w, self.tire_r * 0.68, self.tire_r * 0.24])
                    parts.append((p.quads(cell), rim, p.localPosition))
        for q, mat, center in parts:
            n = np.cross(q[:, 2] - q[:, 0], q[:, 3] - q[:, 1])
            inward = (n * (q.mean(1) - center)).sum(1) > 0   # 車体の座標は左手系なので、外向きの面は負になる
            q[inward] = q[inward][:, ::-1]
            Q += list(q)
            C += [mat.rgba] * len(q)
            M += [(mat.smooth, mat.metal, float(mat.coat))] * len(q)
        M = np.array(M)
        return np.array(Q), np.array(C, float) / 255, M[:, 0], M[:, 1], M[:, 2]
