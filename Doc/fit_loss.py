#!/usr/bin/env python3
"""
fit_loss.py —— 超电变换器损耗系数拟合（配合 Doc/超电功率标定流程.md）

用法：
    python fit_loss.py --static static.csv --charge charge.csv --ab ab.csv
    （每个参数都可以给多个文件；只做部分步骤也可以，缺的组系数为 0）

输入：调试器导出的 CSV，列名形如 "pwr_cal.d_avg" 或 "pwr_cal.d_avg [f32]"，必须包含 pwr_cal.seq。
输出：每组拟合结果与残差统计 + 可直接粘进 Board_Config.c 的 .loss 代码。

模型：P_loss = p_board + a0 + a1·|I_L| + a2·I_L²    （按 充电/放电 × Buck/BB 分 4 组）
窗口内用 il_abs_avg、il2_avg（|I_L| 与 I_L² 的窗口均值）作为回归量，对线性模型是精确的。
"""
import argparse
import csv
import math
import statistics as st
import sys

FIELDS = ['seq', 'd_avg', 'il_avg', 'il_abs_avg', 'il2_avg', 'bb_frac', 'run_frac',
          'il_pos_frac', 'vin_avg', 'vcap_avg']
PURE_LO, PURE_HI = 0.01, 0.99      # 占比判据：< 0.01 视为 0，> 0.99 视为 1
MIN_ABS_IL = 0.6                   # 充/放电窗口要求 |I_L| 均值 ≥ 0.6 A（避开 ±0.5 A 过渡区）
AB_MAX_GAP = 40                    # B 窗口两侧最近 A 窗口的序号距离上限（20 s）
AB_JUMP_W = 3.0                    # 前后 A 窗口 d_avg 相差超过 3 W 视为中途换了负载档，不做插值


# ---------------------------------------------------------------- 读 CSV
def load_windows(paths):
    rows = {}
    for p in paths:
        with open(p, newline='', encoding='utf-8-sig') as f:
            r = csv.reader(f)
            head = next(r)
            col = {}
            for i, h in enumerate(head):
                name = h.split(' [')[0].strip()
                if name.startswith('pwr_cal.'):
                    col[name[len('pwr_cal.'):]] = i
            miss = [k for k in FIELDS if k not in col]
            if miss:
                sys.exit(f'[错误] {p} 缺少列：' + ', '.join('pwr_cal.' + m for m in miss))
            for line in r:
                try:
                    w = {k: float(line[col[k]]) for k in FIELDS}
                except (ValueError, IndexError):
                    continue
                key = (p, int(w['seq']))
                if key not in rows and w['seq'] > 0:
                    rows[key] = w
    # 每个文件内按序号排序，文件之间顺序拼接（A/B 插值只在同一文件内进行）
    out = {}
    for (p, s), w in sorted(rows.items(), key=lambda kv: (kv[0][0], kv[0][1])):
        out.setdefault(p, []).append(w)
    return out


def is0(x): return x < PURE_LO
def is1(x): return x > PURE_HI


# ---------------------------------------------------------------- 最小二乘
def solve(A, b):
    """高斯消元解小型线性方程组（带部分主元）"""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[piv][c]) < 1e-12:
            return None
        M[c], M[piv] = M[piv], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    return [M[i][n] / M[i][i] for i in range(n)]


def fit_group(samples):
    """samples: [(il_abs, il2, y)] → (a0, a1, a2, order, 残差列表)"""
    n = len(samples)
    if n == 0:
        return (0.0, 0.0, 0.0, -1, [])
    span = max(s[0] for s in samples) - min(s[0] for s in samples)
    if n >= 6 and span >= 1.0:
        order = 2
    elif n >= 3 and span >= 0.3:
        order = 1
    else:
        order = 0
    X = []
    for a, a2, _ in samples:
        X.append([1.0, a, a2][:order + 1])
    y = [s[2] for s in samples]
    k = order + 1
    AtA = [[sum(X[i][p] * X[i][q] for i in range(n)) for q in range(k)] for p in range(k)]
    Aty = [sum(X[i][p] * y[i] for i in range(n)) for p in range(k)]
    coef = solve(AtA, Aty)
    if coef is None:                      # 奇异：退回常数项
        coef, order = [st.mean(y)], 0
    coef = (coef + [0.0, 0.0, 0.0])[:3]
    res = [y[i] - (coef[0] + coef[1] * samples[i][0] + coef[2] * samples[i][1]) for i in range(n)]
    return (coef[0], coef[1], coef[2], order, res)


# ---------------------------------------------------------------- 主流程
def main(argv=None):
    ap = argparse.ArgumentParser(description='超电变换器损耗系数拟合')
    ap.add_argument('--static', nargs='*', default=[], help='步骤 1：停波空载 CSV')
    ap.add_argument('--charge', nargs='*', default=[], help='步骤 2：空载充电 CSV')
    ap.add_argument('--ab', nargs='*', default=[], help='步骤 3：恒功率负载 A/B 交替 CSV')
    ap.add_argument('--p-board', type=float, default=None, help='手动指定 p_board_w（不给 --static 时使用）')
    args = ap.parse_args(argv)

    # ---- 步骤 1：p_board ----
    p_board = 0.0
    if args.static:
        ws = [w for f in load_windows(args.static).values() for w in f if is0(w['run_frac'])]
        if not ws:
            sys.exit('[错误] static 数据里没有 run_frac = 0 的窗口')
        p_board = st.median(w['d_avg'] for w in ws)
        print(f'[静态] 窗口 {len(ws)} 个，p_board_w = {p_board:.3f} W'
              f'（窗口间标准差 {st.pstdev([w["d_avg"] for w in ws]):.3f} W）')
    elif args.p_board is not None:
        p_board = args.p_board
        print(f'[静态] 使用手动指定 p_board_w = {p_board:.3f} W')
    else:
        print('[警告] 没有 --static 也没有 --p-board，p_board_w 按 0 处理（充电组 a0 会吸收自耗）')

    groups = {(d, m): [] for d in ('CHG', 'DIS') for m in ('BUCK', 'BB')}

    def mode_of(w):
        if is0(w['bb_frac']): return 'BUCK'
        if is1(w['bb_frac']): return 'BB'
        return None

    # ---- 步骤 2：充电 ----
    n_chg_drop = 0
    for f in load_windows(args.charge).values():
        for w in f:
            md = mode_of(w)
            if (md and is1(w['run_frac']) and is1(w['il_pos_frac'])
                    and w['il_abs_avg'] >= MIN_ABS_IL):
                groups[('CHG', md)].append((w['il_abs_avg'], w['il2_avg'], w['d_avg'] - p_board))
            else:
                n_chg_drop += 1
    if args.charge:
        print(f'[充电] 剔除混合/过渡窗口 {n_chg_drop} 个')

    # ---- 步骤 3：放电 A/B ----
    n_ab_drop = 0
    for f in load_windows(args.ab).values():
        idx_a = [i for i, w in enumerate(f) if is0(w['run_frac'])]
        for i, w in enumerate(f):
            md = mode_of(w)
            if not (md and is1(w['run_frac']) and is0(w['il_pos_frac']) and w['il_abs_avg'] >= MIN_ABS_IL):
                if not is0(w['run_frac']):
                    n_ab_drop += 1
                continue
            before = [j for j in idx_a if j < i]
            after = [j for j in idx_a if j > i]
            jb = before[-1] if before else None
            ja = after[0] if after else None
            sb, sa = (f[jb]['seq'] if jb is not None else None), (f[ja]['seq'] if ja is not None else None)
            s = w['seq']
            ok_b = jb is not None and s - sb <= AB_MAX_GAP
            ok_a = ja is not None and sa - s <= AB_MAX_GAP
            if ok_b and ok_a and abs(f[ja]['d_avg'] - f[jb]['d_avg']) <= AB_JUMP_W:
                t = (s - sb) / (sa - sb)       # 前后 A 相近：线性插值，抵消慢漂
                d_ref = f[jb]['d_avg'] + t * (f[ja]['d_avg'] - f[jb]['d_avg'])
            elif ok_b:
                d_ref = f[jb]['d_avg']         # 前后 A 差太多（中途换了负载档）：只信 B 之前的 A
            elif ok_a:
                d_ref = f[ja]['d_avg']
            else:
                n_ab_drop += 1
                continue
            groups[('DIS', md)].append((w['il_abs_avg'], w['il2_avg'], w['d_avg'] - d_ref))
    if args.ab:
        print(f'[放电] 剔除混合/过渡/无参考窗口 {n_ab_drop} 个')

    # ---- 拟合 ----
    print('\n组别        样本  |I_L|范围(A)    阶次   a0(W)     a1(W/A)   a2(W/A²)  残差均值  残差σ   残差max')
    coefs = {}
    for key in [('CHG', 'BUCK'), ('CHG', 'BB'), ('DIS', 'BUCK'), ('DIS', 'BB')]:
        smp = groups[key]
        a0, a1, a2, order, res = fit_group(smp)
        coefs[key] = (a0, a1, a2)
        name = f'{key[0]}-{key[1]}'
        if order < 0:
            print(f'{name:<10}  {0:>4}  —               —      （无数据，系数置 0）')
            continue
        lo, hi = min(s[0] for s in smp), max(s[0] for s in smp)
        print(f'{name:<10}  {len(smp):>4}  {lo:5.2f} ~ {hi:5.2f}   {order:>3}  {a0:8.3f}  {a1:8.4f}  {a2:8.5f}'
              f'  {st.mean(res):7.3f}  {st.pstdev(res):6.3f}  {max(abs(r) for r in res):6.3f}')
        if order < 2:
            print(f'            ↳ 样本不足或电流覆盖窄，已降为 {order} 阶')

    # ---- 输出 C 代码 ----
    def c3(k):
        a0, a1, a2 = coefs[k]
        return f'{{ {a0:.4f}f, {a1:.5f}f, {a2:.6f}f }}'
    print('\n/* ---- 粘贴到 Board_Config.c 本板配置，替换原 .loss = { ... } ---- */')
    print('        .loss             = {')
    print(f'            .p_board_w = {p_board:.4f}f,')
    print('            .c = {')
    print(f'                [LOSS_CHG] = {{ [LOSS_BUCK] = {c3(("CHG","BUCK"))}, [LOSS_BB] = {c3(("CHG","BB"))} }},')
    print(f'                [LOSS_DIS] = {{ [LOSS_BUCK] = {c3(("DIS","BUCK"))}, [LOSS_BB] = {c3(("DIS","BB"))} }},')
    print('            },')
    print('            .valid = 1U,')
    print('        },')
    return p_board, coefs


if __name__ == '__main__':
    main()
