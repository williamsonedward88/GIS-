"""用 GDAL 读取成本栅格的第一波段、地理变换和坐标系。"""
from __future__ import annotations

import numpy as np
from osgeo import gdal

from ..core.types import CostGrid, GeoTransform


def read_raster_via_gdal(source):
    """读取栅格 → (arr: float32 HxW, GeoTransform, crs_wkt)。

    - 支持 QgsRasterLayer 和 str 路径
    - 把 NoData 和掩膜里的无效像元置为 NaN
    - 拒绝有效的负成本，避免在双向模型中产生负环
    - 支持 Int16 / UInt16 / Float32 / Float64
    """
    if hasattr(source, "source"):
        src = source.source()
        name = source.name()
        if src.startswith("file://"):
            src = src[7:]
    else:
        src = str(source)
        name = src

    ds = gdal.Open(src)
    if ds is None:
        raise RuntimeError(f"GDAL 无法打开栅格：{name}（path={src}）")

    try:
        band = ds.GetRasterBand(1)
        arr = band.ReadAsArray()
        if arr is None:
            raise RuntimeError(f"栅格读取失败：{name}")

        invalid = ~np.isfinite(arr)
        nodata = band.GetNoDataValue()
        if nodata is not None:
            invalid |= arr == nodata

        flags = band.GetMaskFlags()
        if flags not in (gdal.GMF_ALL_VALID, gdal.GMF_NODATA):
            # 单独保存的掩膜可与 NoData 同时存在。0 表示不可用。
            validity = band.GetMaskBand().ReadAsArray()
            if validity is None:
                raise RuntimeError(f"栅格有效性掩膜读取失败：{name}")
            invalid |= validity == 0

        negative = ~invalid & (arr < 0)
        negative_count = np.count_nonzero(negative)
        if negative_count:
            min_cost = float(arr[negative].min())
            raise ValueError(
                f"成本栅格「{name}」含 {negative_count:,} 个有效负值"
                f"（最小值 {min_cost:g}）。当前成本模型要求可通行像元的成本大于零，"
                "双向通行时负边权可能形成负环。若负值表示禁行区，"
                "请在栅格中将其标记为 NoData；否则请修正成本模型。"
            )

        arr = arr.astype(np.float32)
        arr[invalid] = np.nan

        g = ds.GetGeoTransform()
        if g is None or g[0] is None:
            raise RuntimeError(f"栅格缺少 geotransform：{name}")

        gt = GeoTransform(x0=g[0], dx=g[1], y0=g[3], dy=g[5])
        crs_wkt = ds.GetProjection() or ""
    finally:
        ds = None

    return arr, gt, crs_wkt


def load_cost_layer(layer) -> CostGrid:
    """读取已经计算好的成本栅格。

    - NoData、无效像元和零值设为 inf（不可通行）
    - 有效负值报错，正值保留
    """
    if layer is None:
        raise ValueError("传入的图层是 None")

    cost, gt, crs_wkt = read_raster_via_gdal(layer)

    cost[~np.isfinite(cost) | (cost == 0)] = np.inf

    n_valid = int(np.isfinite(cost).sum())
    if n_valid == 0:
        raise ValueError("成本栅格全部不可通行（全部无效或为零）")

    return CostGrid(cost=cost, gt=gt, crs_wkt=crs_wkt, name=layer.name())
