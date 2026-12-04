#!/usr/bin/env python3
"""record_response.py 로 만든 두 기록(예: MuJoCo 와 실물)을 비교한다. ROS 불필요.

    ros2 run arm_mujoco compare_responses.py mujoco.csv real.csv --labels mujoco real --plot cmp.png

출력 (관절별, 단위 deg)
    track A / track B : 각 기록에서 명령과 상태의 차이 (RMS, 최대)
    lag A / lag B     : 상태가 명령보다 늦는 시간 [ms] (명령을 늦춰서 가장 잘 맞는 지연)
    A vs B            : 같은 동작에서 두 기록의 상태 차이 (RMS, 최대)

두 기록은 동작(move)마다 "명령이 움직이기 시작한 순간"을 0 으로 맞춰 비교한다.
"""

import argparse
import sys

import numpy as np

JOINT_NAMES = ('base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch')
GRID_DT = 0.01


def load(path):
    data = np.genfromtxt(path, delimiter=',', names=True)
    return {
        't': data['t'],
        'move': data['move'].astype(int),
        'ref': np.column_stack([data[f'ref_{n}'] for n in JOINT_NAMES]),
        'fb': np.column_stack([data[f'fb_{n}'] for n in JOINT_NAMES]),
    }


def moves(record):
    """동작별로 (명령이 움직이기 시작한 시점 기준 시간, ref, fb)."""
    out = {}
    for number in np.unique(record['move']):
        mask = record['move'] == number
        t, ref, fb = record['t'][mask], record['ref'][mask], record['fb'][mask]
        changed = np.where(np.any(np.abs(ref - ref[0]) > 1e-6, axis=1))[0]
        start = t[max(changed[0] - 1, 0)] if len(changed) else t[0]
        out[int(number)] = (t - start, ref, fb)
    return out


def resample(t, values, grid):
    return np.column_stack([np.interp(grid, t, values[:, j]) for j in range(values.shape[1])])


def lag_ms(t, ref, fb):
    """ref 를 얼마나 늦추면 fb 와 가장 잘 맞는지 [ms]. 움직임이 없으면 nan."""
    if np.ptp(ref) < 1e-3:
        return float('nan')
    grid = np.arange(t[0], t[-1], 0.002)
    r, f = np.interp(grid, t, ref), np.interp(grid, t, fb)
    best, best_cost = 0, None
    for shift in range(0, 250):                      # 0 ~ 500 ms
        cost = np.mean((r[:len(r) - shift] - f[shift:]) ** 2)
        if best_cost is None or cost < best_cost:
            best, best_cost = shift, cost
    return best * 2.0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('a')
    parser.add_argument('b')
    parser.add_argument('--labels', nargs=2, default=['A', 'B'])
    parser.add_argument('--plot', default=None, help='PNG file to write')
    args = parser.parse_args()

    rec_a, rec_b = load(args.a), load(args.b)
    moves_a, moves_b = moves(rec_a), moves(rec_b)
    common = sorted(set(moves_a) & set(moves_b))
    if not common:
        print('the two recordings share no moves', file=sys.stderr)
        return 1

    track = {0: [], 1: []}
    diff = []
    aligned = []
    for number in common:
        (ta, ref_a, fb_a), (tb, ref_b, fb_b) = moves_a[number], moves_b[number]
        grid = np.arange(0.0, min(ta[-1], tb[-1]), GRID_DT)
        ra, fa = resample(ta, ref_a, grid), resample(ta, fb_a, grid)
        rb, fb = resample(tb, ref_b, grid), resample(tb, fb_b, grid)
        track[0].append(ra - fa)
        track[1].append(rb - fb)
        diff.append(fa - fb)
        aligned.append((grid, ra, fa, fb))
    track = {k: np.vstack(v) for k, v in track.items()}
    diff = np.vstack(diff)

    la, lb = args.labels
    deg = np.degrees
    print(f'{len(common)} moves compared, {len(diff) * GRID_DT:.1f} s  (angles in deg)')
    print(f'{"joint":<15}{"track " + la:>18}{"track " + lb:>18}'
          f'{"lag " + la:>12}{"lag " + lb:>12}{la + " vs " + lb:>20}')
    print(f'{"":<15}{"rms / max":>18}{"rms / max":>18}{"[ms]":>12}{"[ms]":>12}{"rms / max":>20}')
    for j, name in enumerate(JOINT_NAMES):
        cells = []
        for k in (0, 1):
            e = deg(track[k][:, j])
            cells.append(f'{np.sqrt(np.mean(e ** 2)):.2f} / {np.max(np.abs(e)):.2f}')
        lags = [lag_ms(r['t'], r['ref'][:, j], r['fb'][:, j]) for r in (rec_a, rec_b)]
        d = deg(diff[:, j])
        versus = f'{np.sqrt(np.mean(d ** 2)):.2f} / {np.max(np.abs(d)):.2f}'
        print(f'{name:<15}{cells[0]:>18}{cells[1]:>18}{lags[0]:>12.0f}{lags[1]:>12.0f}'
              f'{versus:>20}')

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(len(JOINT_NAMES), 1, figsize=(11, 9), sharex=True)
        offset = 0.0
        for grid, ra, fa, fb in aligned:
            for j, ax in enumerate(axes):
                first = offset == 0.0
                ax.plot(grid + offset, deg(ra[:, j]), color='0.6', lw=1.0,
                        label='command' if first else None)
                ax.plot(grid + offset, deg(fa[:, j]), color='C0', lw=1.2,
                        label=la if first else None)
                ax.plot(grid + offset, deg(fb[:, j]), color='C1', lw=1.2, ls='--',
                        label=lb if first else None)
            offset += grid[-1] + GRID_DT
        for ax, name in zip(axes, JOINT_NAMES):
            ax.set_ylabel(f'{name} [deg]')
            ax.grid(alpha=0.3)
        axes[0].legend(loc='upper right', ncol=3)
        axes[-1].set_xlabel('time [s] (moves joined end to end)')
        fig.tight_layout()
        fig.savefig(args.plot, dpi=110)
        print(f'plot written to {args.plot}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
