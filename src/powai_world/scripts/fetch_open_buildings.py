"""Needs: fsspec aiohttp requests tifffile imagecodecs numpy zarr>=3
Open Buildings 2.5D Temporal Dataset, Google Research (CC BY 4.0 / ODbL).
Reads the Powai window of Google's Open Buildings 2.5D Temporal tile (2023) over HTTP range requests."""
from pathlib import Path

import fsspec
import numpy as np
import tifffile
import zarr

URL = 'https://storage.googleapis.com/open-buildings-temporal-data/v1/geotiffs/3be7c_2023_06_30/tile_Le9ixN735Fg.tif'
X0, Y1, PX = 270548.0, 2123600.0, 0.5                     # tile corner (UTM 43N) and pixel size
E0, E1, N0, N1 = 279000.0, 280900.0, 2114800.0, 2116500.0  # Powai area plus a margin
c0, c1 = int((E0 - X0) / PX), int((E1 - X0) / PX)
r0, r1 = int((Y1 - N1) / PX), int((Y1 - N0) / PX)
with fsspec.open(URL, 'rb', block_size=2**20) as f:
    store = tifffile.TiffFile(f).aszarr(level=0)
    z = zarr.open(store, mode='r')
    height = np.asarray(z[1, r0:r1, c0:c1], dtype=np.float32)
    presence = np.asarray(z[2, r0:r1, c0:c1], dtype=np.float32)
print('window', height.shape, 'height range', float(np.nanmin(height)), float(np.nanmax(height)),
      'share with buildings', float((presence > 0.5).mean()))


def halve(a):  # 0.5 m -> 1 m by averaging 2x2
    h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
    return a[:h, :w].reshape(h // 2, 2, w // 2, 2).mean(axis=(1, 3))


OUT = Path(__file__).resolve().parents[1] / 'data' / 'open_buildings_2023.npz'
np.savez_compressed(OUT, height=halve(height).astype(np.float16),
                    presence=halve(presence).astype(np.float16), easting0=X0 + c0 * PX, northing1=Y1 - r0 * PX, pixel=1.0)
