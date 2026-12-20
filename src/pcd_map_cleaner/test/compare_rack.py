"""Compare two classifications of this field. The measurement box is for QA only."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
import yaml

from audit_field import cloud


def compare(old, new):
    before, after = [cloud(folder/'comparison.pcd', 4) for folder in (old, new)]
    assert np.array_equal(before[:, :3], after[:, :3])
    poses = [np.array(yaml.safe_load((folder/'alignment.yaml').read_text())['T_scan_from_prior_m'])
             for folder in (old, new)]
    np.testing.assert_allclose(*poses, atol=1e-6)
    t = poses[1]
    removed = [np.isin(c[:, 3].view('<u4'), [0xf34944, 0xe25bce, 0xff6022])
               for c in (before, after)]
    delta = removed[1] & ~removed[0]
    x, y, z = after[:, :3].T
    roi = (x > 5.58) & (x < 6.38) & (y > -3.74) & (y < -2.92) & (z > .54) & (z < 1.31)
    x, y = x[roi], y[roi]
    p = (after[roi, :3] - t[:3, 3]) @ t[:3, :3]
    cad = p[:, 2] - 1.61
    report = json.loads((new/'report.json').read_text())
    fit = min(report['foot_extension']['fits'],
              key=lambda f: np.linalg.norm(p.mean(axis=0)[:2] - f['origin_prior_m'][:2]))
    q = p - fit['origin_prior_m']
    a, b, c = fit['local_plane']
    local = q[:, 2] - a*q[:, 0] - b*q[:, 1] - c
    kept = [~r[roi] for r in removed]
    band = (cad >= .04) & (cad < .10)
    near = abs(local) <= .025

    def counts(mask):
        return dict(raw=int(mask.sum()), previous=int((mask & kept[0]).sum()),
                    refined=int((mask & kept[1]).sum()))

    stats = dict(baseline=old.name, additional_removed=int(delta.sum()),
                 restored=int((removed[0] & ~removed[1]).sum()),
                 additional_inside_box=int(delta[roi].sum()),
                 above_cad_4_to_10_cm=counts(band), measured_plane_plus_minus_2_5_cm=counts(near),
                 min_added_height_m=float(local[delta[roi]].min()) if delta[roi].any() else None)
    print(new, stats)
    (new/'rack_comparison.json').write_text(json.dumps(stats, indent=2)+'\n')

    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig, axes = plt.subplots(2, 2, figsize=(10, 6.3), height_ratios=[1.7, 1],
                             layout='constrained')
    for col, (name, keep) in enumerate(zip(('原清理结果', '局部追踪后'), kept)):
        top, side = axes[:, col]
        sel = band & keep
        top.scatter(x[sel], y[sel], s=3, color='#b34b25', linewidths=0, alpha=.72)
        top.set(xlim=(5.58, 6.38), ylim=(-3.74, -2.92), ylabel='Y (m)', aspect='equal')
        top.set_title(f'{name}   ·   {sel.sum():,} 点', fontproperties=font, size=14)
        side.axhspan(-2.5, 2.5, color='#e0f3f1')
        for mask, color in [(near, '#00796d'), (~near, '#b34b25')]:
            show = mask & keep & (local > -.045) & (local < .14)
            side.scatter(x[show], local[show]*100, s=2, color=color, linewidths=0, alpha=.55)
        side.set(xlim=(5.58, 6.38), ylim=(-4.5, 14), xlabel='X (m)', yticks=[-2.5, 0, 2.5, 5, 10])
        side.set_ylabel('距实测面 (cm)', fontproperties=font)
        for ax in (top, side):
            ax.set_axisbelow(True)
            ax.grid(color='#d7e0e6', linewidth=.55)
            ax.spines[['top', 'right']].set_visible(False)
    fig.suptitle('一级平台架脚   /   上图为先验面以上 4–10 cm 的俯视图，下图为同一区域侧视图',
                 fontproperties=font, size=15, color='#243747')
    fig.savefig(new/'rack_comparison.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    compare(*map(Path, sys.argv[1:]))
