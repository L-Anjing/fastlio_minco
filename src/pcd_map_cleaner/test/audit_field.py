"""Independent, field-specific region and serialized-record audit. No input writes."""
from pathlib import Path
import sys
import json

import numpy as np
import yaml
from scipy.spatial import cKDTree


def cloud(path, width):
    with path.open('rb') as f:
        for line in f:
            if line.startswith(b'POINTS '):
                count = int(line.split()[1])
            if line.startswith(b'DATA '):
                assert line.strip() == b'DATA binary'
                break
        off = f.tell()
    assert path.stat().st_size == off + count * width * 4
    return np.memmap(path, '<f4', mode='r', offset=off, shape=(count, width))


def audit(folder):
    report = json.loads((folder/'report.json').read_text())
    alignment = yaml.safe_load((folder/'alignment.yaml').read_text())
    pose = np.array(alignment['T_scan_from_prior_m'])
    raw = cloud(Path(report['input_path']), 8)
    comp = cloud(folder/'comparison.pcd', 4)
    xyz = raw[:, :3]
    color = comp[:, 3].view('<u4')
    remove = np.isin(color, [0xf34944, 0xe25bce, 0xff6022])
    assert np.array_equal(comp[:, :3], xyz)
    for filename, selected in [('scans_cleaned', ~remove), ('removed', remove),
                               ('uncertain', color == 0xffba30)]:
        subset = cloud(folder/(filename+'.pcd'), 8)
        assert np.array_equal(raw[selected].view('u4'),subset.view('u4'))
    result = {'binary_records_and_order_verified': True}

    def record(name, mask):
        result[name] = dict(total=int(mask.sum()), deleted=int((mask & remove).sum()))

    # Continuous analytic CAD outline, independent of the program's rasterization.
    p = ((xyz - pose[:3,3]) @ pose[:3,:3]).astype('f4')
    u,v,h = p.T
    outside = ((u<0)|(u>7.5)|(v<0)|(v>11.1)|((u>7)&((v<2.55)|(v>8.55))))
    record('outside', outside)
    assert not (outside & remove).any()
    x,y,z = xyz.T
    for cx,cy,name in [(3.006,-1.384,'left'),(7.011,-1.410,'right')]:
        radius = np.hypot(x-cx, y-cy)
        record(name+'_shaft', (radius>.105)&(radius<.176)&(z>.08)&(z<1.70))
        record(name+'_floor', (radius<.36)&(radius>.20)&(abs(z)<.035))
    # Hand-selected boxes, not semantic truth labels.
    record('platform_object', (x>5.58)&(x<6.38)&(y>-3.74)&(y<-2.92)&(z>.76)&(z<1.31))
    record('platform_floor', (x>5.58)&(x<6.38)&(y>-3.74)&(y<-2.92)&(abs(z-.60)<.035))
    record('right_box', (x>7.31)&(x<7.79)&(y>-1.65)&(y<-1.24)&(z>.10)&(z<.35))
    record('right_box_floor', (x>7.31)&(x<7.79)&(y>-1.65)&(y<-1.24)&(abs(z+.03)<.03))
    record('edge_barrier', (x>2.53)&(x<2.9)&(y>-6.82)&(y<-6.73)&(z>.82)&(z<1.4))
    prior = cloud(folder/'prior_aligned.pcd',3)
    tree = cKDTree(prior)
    near = np.zeros(len(raw),bool)
    ids = np.flatnonzero(~outside)
    near[ids] = tree.query(xyz[ids],distance_upper_bound=.04,workers=4)[0] < .04
    for name,mask in [('ground',abs(h-1.01)<.04),('level1',abs(h-1.61)<.04),
                      ('level2',abs(h-1.91)<.04),('ramp',(u>2)&(u<3)&(v>4.5)&(v<8.5)),
                      ('stair',(u>2)&(u<3)&(v>3.2)&(v<4.5)),
                      ('wall',(abs(v-2.55)<.05)&(u>3)&(h>1.06)&(h<1.57))]:
        record(name+'_near_model',near&mask)
    record('all_near_model',near)
    print(json.dumps(result,indent=2))
    (folder/'audit.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        audit(Path(arg))
