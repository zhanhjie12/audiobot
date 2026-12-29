"""Fast contract tests. The paired replay runs the actual, pinned ONNX weights."""
import hashlib
from types import SimpleNamespace

import numpy as np
from PIL import Image
import pytest

from brain.deep_match import VERSION, combined_cost, compatible_pair, evidence, pack, similarities, unpack
from brain.instances import review
from brain.semantic import landmarks, reidentify
from brain.spatial_memory import scene_id
from vlm.observer import LocalObserver
from vlm import deep
from vlm.reid_eval import stats


def embedding(index):
    return {"version": VERSION,
            **{key: pack([int(i == index) for i in range(width)], width)
               for key, width in (("dino",384), ("clip",512))}}


def obj(index=0):
    return dict(name="瓶子", box=[100, 200, 200, 300], appearance=[120]*27,
                stripes=[120]*36, deep=embedding(index))


def test_compact_cosine_and_corruption():
    a, b = embedding(0), embedding(1)
    assert similarities(a,a)==(1.,1.)
    assert similarities(a,b)==(0.,0.)
    assert not compatible_pair(a,b)
    assert not compatible_pair(a,None)
    with pytest.raises(ValueError):
        similarities(a,dict(a,version="other"))
    with pytest.raises(ValueError):
        unpack(a["clip"],384)
    for v in ([0.,0.], [np.nan,1.], [np.inf, 0.], [1.]):
        with pytest.raises(ValueError):
            pack(v,2)


def test_old_memory_and_disabled_mode():
    assert combined_cost(.37,evidence({},{})) == .37
    assert combined_cost(.1,evidence(obj(),{})) > 1
    assert combined_cost(1.1,dict(compatible=True,dino=1.,clip=1.)) > 1


def test_second_frame_required_for_reid():
    a = obj()
    assert not review([a],[obj(1)],[],1)
    assert not review([a],[dict(a,deep=None)],[],1)
    pair = review([a],[a],[],1)[0]
    assert pair["deep"] == pair["first_deep"]
    bad = dict(pair,first_deep=embedding(2))
    assert not evidence(pair,bad)["compatible"]


def test_nearby_identical_colours_separated_by_embedding():
    def record(k):
        pair = review([obj(k)], [obj(k)], [], k+1)[0]
        return dict(pair, xyz=[1+.01*k,1.,.2], geometry_source="simulation")
    entries = [dict(target="loc:瓶子", instances=[record(0),record(1)], station="A", observer_xy=[0,1],
                    status="confirmed", audit_seq=1, snap="a.jpg", expires_at=99)]
    new = dict(record(1), id="I3-1", xyz=[1.,1.,.2])
    assert reidentify([new], landmarks(entries), "B", [1,0])
    assert new["id"] == "I2-1" and new["cross_view"] and new["deep_match"]["dino"] == 1
    # A perfect embedding must not override metric disagreement.
    far = dict(record(1), id="I4-1", xyz=[4.,1.,.2])
    assert reidentify([far],landmarks(entries),"B",[1,0]) and far["id"] == "I4-1"


def test_tensor_and_shapes():
    image=Image.new("RGB",(8,60),"red")
    dino, clip = deep.tensor(image,True),deep.tensor(image,False)
    assert dino.shape == clip.shape == (1,3,224,224)
    assert dino.dtype == np.float32 and dino.flags.c_contiguous
    assert not np.allclose(dino,clip)
    assert dino[0,0,0,0] != dino[0,0,112,112]


def test_install_skips_verified_and_refuses_invalid(tmp_path,monkeypatch):
    path=tmp_path/"tower.onnx"
    path.write_bytes(b"test")
    monkeypatch.setattr(deep,"MODELS",{"tower":("r","f",hashlib.sha256(b"test").hexdigest())})
    monkeypatch.setattr(deep,"urlopen",lambda *a,**kw: pytest.fail("unexpected download"))
    deep.install(tmp_path)
    path.write_bytes(b"bad")
    with pytest.raises(ValueError):
        deep.install(tmp_path)
    assert path.read_bytes()==b"bad"


def test_stats_count_both_types_of_error():
    pairs=[dict(same=True,new=True),dict(same=True,new=False),dict(same=False,new=True)]
    assert stats(pairs,"new")==dict(correct=1,false_merge=1,missed=1,matched=1,precision=.5,recall=.5)


def test_explicit_deep_mode_isolated_and_strict(monkeypatch):
    monkeypatch.delenv("AUDITBOT_REID_DIR",raising=False)
    model = SimpleNamespace(base_url="http://localhost:8091/v1")
    cfg = {"arena": {}, "brain": {}}
    base = scene_id(cfg,True)
    assert LocalObserver(model).for_query("瓶子").encoder is None
    monkeypatch.setenv("AUDITBOT_REID_DIR","test")
    assert scene_id(cfg,True) != base
    def unavailable(folder):
        raise ValueError("missing weights")
    monkeypatch.setattr(deep,"load_encoder",unavailable)
    with pytest.raises(ValueError,match="missing weights"):
        LocalObserver(model)
    encoder = object()
    monkeypatch.setattr(deep,"load_encoder",lambda folder: encoder)
    obs = LocalObserver(model)
    assert obs.for_query("瓶子").encoder is encoder


def test_ambiguity_still_rejected_with_deep_features():
    def pair(seq):
        return dict(review([obj()], [obj()], [],seq)[0],xyz=[1.,1.,.2],geometry_source="simulation")
    points = landmarks([dict(target="loc:瓶子",instances=[pair(1),pair(2)],station="A",observer_xy=[0,1],
                             status="confirmed",audit_seq=2,snap="a.jpg",expires_at=99)])
    assert not reidentify([pair(3)], points, "B", [1,0])


def test_tone_gap_and_consensus_are_symmetric():
    a = review([obj()],[obj()],[],1)[0]
    b = review([obj()],[obj()],[],2)[0]
    for k in ("deep","first_deep"):
        a[k]["relative_luma"] = .8
        b[k]["relative_luma"] = .77
    close = evidence(a,b)
    assert close == evidence(b,a)
    assert combined_cost(.55,close) <= 1
    for k in ("deep","first_deep"):
        b[k]["relative_luma"] = .4
    assert combined_cost(.55,evidence(a,b)) > 1


def test_both_vision_towers_and_preprocessing_are_used():
    class Session:
        def __init__(self, key):
            self.key = key
        def run(self, outputs, inputs):
            assert outputs == [self.key]
            assert inputs["pixel_values"].shape == (1,3,224,224)
            return [np.ones((1,1,384) if self.key == "last_hidden_state" else (1,512))]
    enc = object.__new__(deep.Encoder)
    enc.sessions = [Session("last_hidden_state"),Session("image_embeds")]
    sample = obj()
    del sample["deep"]
    enc.annotate_image(Image.new("RGB",(120,100),"white"), [sample])
    assert sample["deep"]["version"] == VERSION
    assert 0 < sample["deep"]["relative_luma"] < 1
    assert compatible_pair(sample["deep"], sample["deep"])
