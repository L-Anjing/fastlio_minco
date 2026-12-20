"""Regression fixtures with distinct poses, CAD offsets and an exterior notch."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile
import numpy as np
import yaml


def write(path, pts):
    pts = np.column_stack((pts, np.arange(len(pts)))).astype('<f4')
    header = f"""VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {len(pts)}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {len(pts)}
DATA binary
"""
    path.write_bytes(header.encode() + pts.tobytes())
    return pts


def read(path):
    return np.frombuffer(path.read_bytes().split(b'DATA binary\n')[1], '<f4').reshape(-1, 4)


def box(x, y, w, d, h):
    def face(a, b, c):
        return np.array(np.meshgrid(a, b, c)).reshape(3, -1).T
    xs, ys, zs = [np.linspace(l, l+v, int(v/.02)+1) for l, v in ((x,w),(y,d),(0,h))]
    return np.vstack([face(xs, ys, [h]), face(xs, [y,y+d], zs), face([x,x+w], ys, zs)])


def run(folder, deg, notch, manual):
    angle = np.deg2rad(deg)
    r = np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1]])
    t = np.array([3.4,-5.1,.27])
    ground = box(0,0,6,4,0)
    if notch:
        ground = ground[(ground[:,0]<4.5) | (ground[:,1]<2.6)]
    model = np.vstack([ground,box(.3,.5,1.5,1,.65),box(2.2,2.6,1.2,.6,1),box(4,.2,1.3,1.1,.4)])
    survey = model.copy()
    survey[len(ground):,2] += .019
    extra = box(2.6,1.1,.51,.47,1.32)
    exterior = box(5,3,.51,.5,1) if notch else box(6.3,2,.5,.5,.9)
    boundary = box(.01,2,.045,.35,1)
    protected = box(1.,2.1,.52,.52,1.)
    pts = np.vstack([survey,extra,exterior,boundary,protected]) @ r.T + t
    write(folder/'prior.pcd', model * 1000 if notch else model)
    raw = write(folder/'scan.pcd', pts)
    cfg = {'protect':[[[.9,2],[1.7,2],[1.7,2.8],[.9,2.8]]]}
    if manual:
        cfg['pairs'] = [[a.tolist(),(r@a+t).tolist()] for a in np.array([[0,0,0],[1,0,0],[0,1,0]])]
    out = folder/str(deg)
    config = folder/'cfg.yaml'
    config.write_text(yaml.safe_dump(cfg))
    cmd = [sys.argv[1],'--prior',folder/'prior.pcd','--input',folder/'scan.pcd',
           '--config',config,'--output',out]
    if manual:
        cmd += ['--bag',folder/'absent']
    subprocess.run(cmd,check=True,stdout=subprocess.DEVNULL)
    result = json.loads((out/'report.json').read_text())
    if manual:
        assert result['temporal']['fallback']
    clean, removed = [read(out/name) for name in ('scans_cleaned.pcd','removed.pcd')]
    idx = removed[:,3].astype(int)
    assert len(idx) > .75*len(extra), len(idx)
    assert result['foot_extension']['additional_removed'] > 0
    lower = extra[idx-len(model),2]
    assert lower.min() > .015
    assert (lower < .07).sum() > 0
    assert (idx>=len(model)).all() and (idx<len(model)+len(extra)).all()
    np.testing.assert_array_equal(clean,np.delete(raw,idx,axis=0))
    pose = np.array(yaml.safe_load((out/'alignment.yaml').read_text())['T_scan_from_prior_m'])
    assert np.linalg.norm(pose[:3,3]-t)<.05 and np.linalg.norm(pose[:3,:3]-r)<.03
    assert subprocess.run(cmd,stderr=subprocess.DEVNULL).returncode == 1
    if manual:
        config.write_text(yaml.safe_dump(dict(cfg,min_overlap=1.01)))
        cmd[cmd.index(out)] = folder/'reject'
        assert subprocess.run(cmd,stdout=subprocess.DEVNULL).returncode == 2
        assert not (folder/'reject'/'scans_cleaned.pcd').exists()
        assert (folder/'reject'/'preview.png').exists()


def raised_deck(folder, height, offset):
    """A platform, a low fixed lip adjacent to a rack, and a measured deck offset."""
    ground = box(0, 0, 5, 4, 0)
    deck = box(.8, .6, 3.4, 2.8, height)
    lip = box(2.86, 1.55, .06, .95, .065) + [0, 0, height]
    model = np.vstack([ground, deck, lip])
    surveyed = model.copy()
    surveyed[len(ground):,2] += offset
    rack = box(2.15, 1.7, .68, .62, .84)
    points = np.vstack([surveyed, rack + [0, 0, height + offset]])
    write(folder/'deck.pcd', model)
    write(folder/'survey.pcd', points)
    outputs = []
    for enabled in [False, True]:
        dest = folder/f'deck_{height}_{enabled}'
        config = folder/'cfg.yaml'
        config.write_text(yaml.safe_dump({'trace_feet':enabled, 'foot_padding':.09, 'initial_pose':[0]*6}))
        subprocess.run([sys.argv[1], '--prior', folder/'deck.pcd', '--input', folder/'survey.pcd',
                        '--config', config, '--output', dest], check=True, stdout=subprocess.DEVNULL)
        idx = read(dest/'removed.pcd')[:,3].astype(int)
        assert (idx >= len(model)).all(), 'fixed detail lost'
        outputs.append(idx)
        result = json.loads((dest/'report.json').read_text())
        assert result['foot_extension']['enabled'] == enabled
    added = np.setdiff1d(outputs[1], outputs[0])
    assert len(added) > 40
    assert not len(np.setdiff1d(outputs[0], outputs[1]))
    relative = rack[added - len(model),2]
    assert relative.min() >= .02 and relative.min() < .07


with tempfile.TemporaryDirectory() as path:
    for params in [(37,True,False),(-114,False,False),(160,True,True)]:
        run(Path(path),*params)
    for height, offset in [(.37, .018), (.83, -.014)]:
        raised_deck(Path(path), height, offset)
