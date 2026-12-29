"""No hardware needed for calibrated RGB-D reconstruction or appearance regression."""
import hashlib
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image
import pytest

from brain.chain import EvidenceChain
from brain.rgbd import decode_depth, record_ros, save_depth, depth_dir
from brain.semantic import landmarks, reidentify, visual_cost
from vlm.dense import backproject, fuse, segment, reconstruct, verified_pairs


def depth_msg():
    stamp = SimpleNamespace(sec=2, nanosec=0)
    return SimpleNamespace(header=SimpleNamespace(frame_id="camera_optical_frame", stamp=stamp),
                           width=3, height=2, step=8, encoding="16UC1", is_bigendian=True,
                           data=np.array([[0, 1000, 2000, 9], [1000, 2000, 3000, 9]], dtype=">u2").tobytes())


def test_ros_encoding_padding_stamp_and_tf(tmp_path):
    msg = depth_msg()
    assert np.allclose(decode_depth(msg), [[0,1,2],[1,2,3]])
    cfg = dict(vision_calibrated=True, camera_intrinsics=dict(width=3, height=2, cx=1, cy=1, fx=3, fy=3,
                                                              distortion=[0.]*5))
    tf = SimpleNamespace(rotation=SimpleNamespace(x=0, y=0, z=0, w=1),
                         translation=SimpleNamespace(x=.2, y=.3, z=.4))
    meta = record_ros(tmp_path/"snaps", "rgb.jpg", msg, 2., tf, cfg)
    assert meta["source"] == "registered_depth" and meta["map_from_camera"][2][3] == .4
    with pytest.raises(ValueError):
        record_ros(tmp_path/"snaps", "late.jpg", msg, 2.01, tf, cfg)
    cfg["camera_intrinsics"]["distortion"][0] = .01
    with pytest.raises(ValueError):
        record_ros(tmp_path/"snaps", "distorted.jpg", msg, 2., tf, cfg)
    msg.encoding = "32FC1"
    msg.step = 12
    msg.data = np.ones((2,3), dtype=">f4").tobytes()
    assert np.allclose(decode_depth(msg), 1.)


@pytest.mark.parametrize("bad", ["frame", "encoding", "step", "truncated"])
def test_reject_malformed_depth(bad):
    msg = depth_msg()
    if bad=="frame":
        msg.header.frame_id = "base_link"
    elif bad=="encoding":
        msg.encoding = "rgb8"
    elif bad=="step":
        msg.step = 5
    else:
        msg.data = msg.data[:-1]
    with pytest.raises(ValueError):
        decode_depth(msg)


def test_backprojection_and_invalid_inputs():
    z = np.array([[0.,np.nan,np.inf],[7.,1.,2.]], dtype=np.float32)
    rgb = np.zeros((2,3,3), dtype=np.uint8)
    k = [2.,2.,1.,1.]
    t = np.eye(4)
    t[:3,3] = [.1,.2,.3]
    sample = backproject(rgb,z,k,t)
    assert np.allclose(sample[0], [[.1,.2,1.3],[1.1,.2,2.3]])
    for invalid in [np.diag([-1,1,1,1]), np.zeros((4,4)), np.eye(3)]:
        with pytest.raises(ValueError):
            backproject(rgb,z,k,invalid)
    with pytest.raises(ValueError):
        backproject(rgb,z[:1],k,t)
    with pytest.raises(ValueError):
        backproject(rgb,z,[0,1,1,1],t)


def test_segment_ignores_background_and_clashing_labels():
    z = np.ones((16,16),np.float32)
    z[:3] = 3.
    sample = backproject(np.zeros((16,16,3),np.uint8), z, [100.,100.,8,8], np.eye(4))
    obj = dict(id="a", xyz=[0,0,1], box=[0,0,1000,1000])
    labels = segment(sample, z.shape, [obj], {"a":1}, False)
    assert np.count_nonzero(labels) == 13*16
    overlap = segment(sample,z.shape,[obj,dict(obj,id="b")],{"a":1,"b":2},False)
    assert overlap.max()==0 and overlap.min()==-1


def test_votes_per_frame_and_conflict():
    def frame(codes):
        return np.ones((len(codes),3)),np.zeros((len(codes),3)),np.array(codes,dtype=np.int32)
    a, b = frame([1,1,1]), frame([1])
    assert fuse([a], .01)[2].tolist()==[0]
    assert fuse([a,b], .01)[2].tolist()==[1]
    for bad in ([2],[-1],[0,1,2]):
        assert fuse([a,b,frame(bad)], .01)[2].tolist()==[0]
    with pytest.raises(ValueError):
        fuse([a],0.)


def example_chain(tmp_path):
    chain = EvidenceChain(str(tmp_path/"chain.jsonl"))
    snaps = tmp_path/"snaps"
    snaps.mkdir()
    for seq in (1,2):
        name = f"rgb{seq}.jpg"
        Image.new("RGB",(32,32),(seq*50,120,120)).save(snaps/name)
        meta = save_depth(snaps,name,np.ones((32,32)),seq,[100,100,16,16],np.eye(4),True)
        digest = hashlib.sha256((snaps/name).read_bytes()).hexdigest()
        d = dict(action="verify", audit_seq=seq, simulated=True, target="loc:瓶子", station="A",
                 snap=name, source_stamp=seq, depth=meta, image_sha256=str(seq), attachment={"sha256":digest})
        if seq==2:
            box = [250,250,750,750]
            obj = dict(id="I2-1", name="瓶子", first_box=box, box=box, xyz=[0,0,1], geometry_source="simulation")
            d.update(action="confirmed", instances=[obj], memory={"scene":"lab"}, candidate_seq=1,
                     candidate_sha256="1")
        chain.append("brain", "视觉决策", "", snap=name, data=d)
    return Path(chain.path), snaps


def test_export_and_audit_integrity(tmp_path):
    chain, snaps = example_chain(tmp_path)
    root = tmp_path/"map"
    result, _ = reconstruct(chain, snaps, root)
    assert result["instances"][0]["id"]=="I2-1" and result["repeated"]>100
    assert (root/"cloud.ply").read_bytes().startswith(b"ply")
    assert (root/"index.html").is_file() and (root/"map.json").is_file()
    (depth_dir(snaps)/"rgb1.jpg.npy").write_bytes(b"invalid")
    with pytest.raises(ValueError, match="审计记录"):
        reconstruct(chain, snaps, root)
    chain.write_text(chain.read_text(encoding="utf8").replace("lab","other"),encoding="utf8")
    with pytest.raises(ValueError, match="审计链"):
        verified_pairs(chain)


def test_reid_preserves_stripes_and_checks_both_views():
    bands = [v for i in range(12) for v in ([90]*3 if i%2 else [200]*3)]
    old = dict(appearance=[145]*27, stripes=bands, first_stripes=bands)
    dark = {k:[v-48 for v in a] for k,a in old.items()}
    assert visual_cost(old,dark)<1
    assert visual_cost(old,dict(old,first_stripes=bands[::-1]))>1
    assert visual_cost(old,dict(appearance=old["appearance"]))==0
    assert visual_cost(old,dict(old,appearance=[145,190,100]*9))>1
    opposing = [90,120,60,200,170,230]*6
    assert visual_cost(old,dict(old,stripes=opposing,first_stripes=opposing))>1


def test_cross_view_needs_independent_appearance_support():
    obj = dict(id="I1-1", xyz=[1,1,.2], geometry_source="simulation",
               previous_seq=1, appearance=[100]*27, stripes=[100]*36, first_stripes=[100]*36)
    def entry(o, name, pose):
        return dict(target="loc:瓶子", instances=[o], station=name, observer_xy=pose,
                    status="confirmed", audit_seq=1, snap="a.jpg", expires_at=100)
    records = landmarks([entry(obj,"A",[0,1]),entry(dict(obj,appearance=[20,180,90]*9),"B",[1,0])])
    assert reidentify([obj],records,"A",[0,1])
    assert not obj.get("cross_view")
