"""Reproducible Q8.8 readout vector generation and RTL comparison fixture."""
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
MODEL = ROOT/'models'/'navigation_readout_int8.npz'
RTL = ROOT/'rtl'
RTL.mkdir(exist_ok=True)
with np.load(MODEL) as data:
    q = data['q'].astype(np.int64)
    b = data['b'].astype(float)
    scale = float(data['scale'])
assert q.shape == (4, 11)
# Scores in units (scale / 256): q * round(features*256) + round(b*256/scale)
bias_int = np.rint(b * 256 / scale).astype(np.int64)
assert np.max(np.abs(bias_int)) < 2**30
(RTL/'weights.hex').write_text(''.join(f'{int(x)&255:02x}\n' for x in q.flat))
(RTL/'bias.hex').write_text(''.join(f'{int(x)&0xffffffff:08x}\n' for x in bias_int))
rng = np.random.default_rng(42)
features = rng.uniform(0, 1, (100, 11))
features[:, :4] = np.rint(features[:, :4] * 16) / 16
features_q = np.rint(features * 256).astype(np.int64)
scores = features_q @ q.T + bias_int
labels = np.argmax(scores, axis=1)
(RTL/'vectors.hex').write_text(''.join(''.join(f'{int(v)&65535:04x}' for v in row[::-1])+'\n' for row in features_q))
(RTL/'expected.hex').write_text(''.join(f'{int(i):01x}\n' for i in labels))
print('Generated 100 deterministic Q8.8 vectors and expected action indices.')
print('NOTE: Q8.8 is a new fixed-point reference; it is not bit-exact FP32 inference.')
