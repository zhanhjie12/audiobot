"""Compact, versioned visual descriptors for the audit chain."""
import base64
import math

VERSION = "dinov2s-clipb32-q8-v1"


def pack(values, width):
    norm = math.hypot(*values)
    if len(values) != width or not math.isfinite(norm) or norm < 1e-8:
        raise ValueError("视觉特征维度或数值无效")
    # Symmetric per-vector scale. Cosine similarity is invariant to this scale.
    scale = 127 / max(abs(float(x)) for x in values)
    return base64.b64encode(bytes(round(float(x)*scale)+128 for x in values)).decode("ascii")


def unpack(value, width):
    raw = base64.b64decode(value, validate=True)
    if len(raw) != width or 0 in raw:
        raise ValueError("视觉特征损坏")
    v = [x-128 for x in raw]
    n = math.hypot(*v)
    if not n:
        raise ValueError("视觉特征全零")
    return [x/n for x in v]


def similarities(a,b):
    if a["version"] != VERSION or b["version"] != VERSION:
        raise ValueError("视觉特征版本不符")
    def cosine(key, width):
        return sum(u*v for u,v in zip(unpack(a[key], width), unpack(b[key], width)))
    return cosine("dino",384), cosine("clip",512)


def compatible_pair(a, b):
    if not a or not b:
        return False
    dino, clip = similarities(a, b)
    return dino >= .3 and clip >= .60


def colour_support(obj):
    """Continuous chroma reliability from the weaker of the two registered crops."""
    def strength(k):
        stripes = obj.get(k)
        if not stripes:
            return 0.
        spread = sum(max(stripes[i:i+3])-min(stripes[i:i+3]) for i in range(0,36,3))/12
        return max(0., min(1., (spread-8)/20))
    return min(strength("stripes"),strength("first_stripes"))


def evidence(a, b):
    """Symmetric two-frame score. Matching a single lucky crop cannot suppress a poor second frame."""
    if not any(v.get(k) is not None for v in (a,b) for k in ("deep", "first_deep")):
        return None
    if not all(v.get(k) for v in (a,b) for k in ("deep", "first_deep")):
        return {"compatible": False}
    pairs = [similarities(a[x], b[y]) for x in ("first_deep","deep") for y in ("first_deep","deep")]
    def score(index):
        p, q, r, s = [pair[index] for pair in pairs]
        worst = min(max(p,q), max(r,s), max(p,r), max(q,s))
        return round(.5*worst + .125*(p+q+r+s), 5)
    dino, clip = score(0), score(1)
    tones = [obj[key].get("relative_luma") for obj in (a,b) for key in ("first_deep","deep")]
    gap = 0.
    if all(v is not None and math.isfinite(v) for v in tones):
        gap = abs(sum(tones[:2])-sum(tones[2:]))/2
    return {"version": VERSION, "dino": dino, "clip": clip,
            "luma_gap": round(gap,4),
            "chroma": round(min(colour_support(a), colour_support(b)), 4),
            "compatible": dino >= .25 and clip >= .55}


def combined_cost(legacy, metrics):
    if metrics is None:
        return legacy
    if not metrics["compatible"] or legacy > 1:
        return math.inf
    distance = .6*(1-metrics["dino"]) + .4*(1-metrics["clip"])
    # The legacy matcher already checks hue contradictions. For low-chroma objects
    # use a stricter acceptance boundary to reduce merges of visually similar instances.
    # Ignore small exposure shifts. Cap this cue because viewpoint changes can also
    # change the background, especially for partly occluded objects.
    tone = min(.6, max(0., metrics["luma_gap"]-.05)*7)
    return (.85*legacy + 1.35*distance + tone) / (1 + .20*metrics["chroma"])
