# pilot_explore/shm_reader.py
"""
Bez-zámková čtečka POSIX sdílené paměti `/dev/shm/robot_lidar_deskewed`
vytvářené službou `9224 LIDAR-PROC` (viz `lidar/core/shm_ring.hpp`).

Podporuje jak ostrý POSIX mmap pod Linuxem, tak připojení lokálního
`bytearray` / `memoryview` bufferu pro přenositelné jednotkové testy.
"""
from __future__ import annotations

import ctypes
import mmap
import os
from dataclasses import dataclass
from typing import Optional

import numpy as np


K_DESKEW_MAGIC = 0x4C324453  # "L2DS"
K_SHM_VERSION = 1
K_CAPACITY = 32
K_MAX_POINTS = 8192
K_GRID_N = 120
K_CELLS = K_GRID_N * K_GRID_N
K_MAX_BOUNDARY_PTS = 512
K_PATCH_SIZE_M = 12.0
K_CELL_SIZE_M = 0.10

K_DEFAULT_SHM_NAME = "/robot_lidar_deskewed"

# Příznaky DeskewFlags (lidar/core/shm_ring.hpp)
FLAG_DEGEN_TRANS = 1 << 0
FLAG_DEGEN_ROT = 1 << 1
FLAG_WHEEL_LIDAR_MISMATCH = 1 << 2
FLAG_SLIP_SUSPECTED = 1 << 3
FLAG_USED_F9R_IMU = 1 << 4
FLAG_USED_ODM = 1 << 5
FLAG_STATIONARY = 1 << 6


class CellClass:
    UNKNOWN = 0
    SMOOTH = 1
    MEDIUM = 2
    ROUGH = 3
    STEP_HAZARD = 4
    SLOPE_HAZARD = 5
    OBSTACLE = 6
    OVERHANG = 7
    NEGATIVE_DROP = 8


class DeskewedPointPodC(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
        ("intensity", ctypes.c_float),
        ("t_offset_ns", ctypes.c_int32),
    ]


class SurfacePatchPodC(ctypes.Structure):
    _fields_ = [
        ("resolution_m", ctypes.c_float),
        ("min_corridor_cor_m", ctypes.c_float),
        ("min_corridor_clear_m", ctypes.c_float),
        ("traversable_cells", ctypes.c_uint32),
        ("hazard_cells", ctypes.c_uint32),
        ("obstacle_cells", ctypes.c_uint32),
        ("boundary_count", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("cls", ctypes.c_uint8 * K_CELLS),
        ("z_mm", ctypes.c_int16 * K_CELLS),
        ("roughness_mm", ctypes.c_uint8 * K_CELLS),
        ("boundary_xyz", (ctypes.c_float * 3) * K_MAX_BOUNDARY_PTS),
    ]


class DeskewedScanSlotC(ctypes.Structure):
    _fields_ = [
        ("seq_guard", ctypes.c_uint64),
        ("t_ref_ns", ctypes.c_uint64),
        ("t_start_ns", ctypes.c_uint64),
        ("point_num", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("delta_t", ctypes.c_double * 3),
        ("delta_q", ctypes.c_double * 4),
        ("pose_t", ctypes.c_double * 3),
        ("pose_q", ctypes.c_double * 4),
        ("cov_diag", ctypes.c_double * 6),
        ("inlier_ratio", ctypes.c_float),
        ("rmse_m", ctypes.c_float),
        ("solve_ms", ctypes.c_float),
        ("v_lidar_m_s", ctypes.c_float),
        ("points", DeskewedPointPodC * K_MAX_POINTS),
        ("surface", SurfacePatchPodC),
    ]


class DeskewedLidarRingShmC(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint32),
        ("reserved_hdr", ctypes.c_uint64),
        ("write_seq", ctypes.c_uint64),
        ("slots", DeskewedScanSlotC * K_CAPACITY),
    ]


assert ctypes.sizeof(DeskewedPointPodC) == 20, ctypes.sizeof(DeskewedPointPodC)
assert ctypes.sizeof(SurfacePatchPodC) == 63776, ctypes.sizeof(SurfacePatchPodC)
assert ctypes.sizeof(DeskewedScanSlotC) == 227824, ctypes.sizeof(DeskewedScanSlotC)
assert ctypes.sizeof(DeskewedLidarRingShmC) == 7290392, ctypes.sizeof(DeskewedLidarRingShmC)


@dataclass
class DeskewedFrame:
    seq: int
    t_ref_ns: int
    flags: int
    v_lidar_m_s: float
    inlier_ratio: float
    rmse_m: float
    solve_ms: float
    min_corridor_cor_m: float
    min_corridor_clear_m: float
    traversable_cells: int
    hazard_cells: int
    obstacle_cells: int
    cls_grid: np.ndarray        # shape (120, 120), uint8
    roughness_mm: np.ndarray    # shape (120, 120), uint8
    z_mm: np.ndarray            # shape (120, 120), int16
    boundary_xyz: np.ndarray    # shape (M, 3), float32


class DeskewedShmReader:
    """Seqlock čtečka pro DeskewedLidarRingShm."""

    def __init__(self, shm_name: str = K_DEFAULT_SHM_NAME):
        self.shm_name = shm_name
        self._fd: Optional[int] = None
        self._mmap: Optional[mmap.mmap] = None
        self._ring: Optional[DeskewedLidarRingShmC] = None
        self._backing_buf = None

    @property
    def is_open(self) -> bool:
        return self._ring is not None

    def open_posix(self) -> bool:
        """Připojí existující POSIX SHM objekt v /dev/shm (pouze pro čtení)."""
        self.close()
        clean_name = self.shm_name.lstrip("/")
        shm_path = os.path.join("/dev/shm", clean_name)
        if not os.path.exists(shm_path):
            return False
        need_bytes = ctypes.sizeof(DeskewedLidarRingShmC)
        try:
            fd = os.open(shm_path, os.O_RDONLY)
            try:
                st = os.fstat(fd)
                if st.st_size < need_bytes:
                    os.close(fd)
                    return False
                mm = mmap.mmap(fd, need_bytes, access=mmap.ACCESS_READ)
            except Exception:
                os.close(fd)
                raise
        except Exception:
            self.close()
            return False

        magic = int.from_bytes(mm[0:4], "little")
        version = int.from_bytes(mm[4:8], "little")
        if magic != K_DESKEW_MAGIC or version != K_SHM_VERSION:
            mm.close()
            os.close(fd)
            return False

        self._fd = fd
        self._mmap = mm
        self._backing_buf = mm
        try:
            self._ring = DeskewedLidarRingShmC.from_buffer(mm)
        except TypeError:
            # Read-only mmap na některých platformách nepodporuje from_buffer -> použije se slice kopie
            self._ring = None
        return True

    def attach_buffer(self, buf: bytearray | memoryview) -> bool:
        """Připojí předem alokovaný buffer (např. bytearray pro testy)."""
        self.close()
        need_bytes = ctypes.sizeof(DeskewedLidarRingShmC)
        if len(buf) < need_bytes:
            return False
        try:
            ring = DeskewedLidarRingShmC.from_buffer(buf)
        except TypeError:
            self._backing_buf = buf
            magic = int.from_bytes(buf[0:4], "little")
            version = int.from_bytes(buf[4:8], "little")
            return magic == K_DESKEW_MAGIC and version == K_SHM_VERSION
        if ring.magic != K_DESKEW_MAGIC or ring.version != K_SHM_VERSION:
            return False
        self._ring = ring
        self._backing_buf = buf
        return True

    def close(self) -> None:
        self._ring = None
        self._backing_buf = None
        if self._mmap is not None:
            try:
                self._mmap.close()
            except Exception:
                pass
            self._mmap = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            except Exception:
                pass
            self._fd = None

    def latest_seq(self) -> int:
        if self._ring is not None:
            return int(self._ring.write_seq)
        if self._backing_buf is not None:
            return int.from_bytes(self._backing_buf[16:24], "little")
        return 0

    def read_slot(self, seq: int) -> Optional[DeskewedFrame]:
        """Přečte daný sekvenční slot pomocí seqlock kontroly a vrátí jeho hlubokou kopii."""
        if seq <= 0 or (self._ring is None and self._backing_buf is None):
            return None

        cur_latest = self.latest_seq()
        if seq > cur_latest:
            return None
        if cur_latest >= K_CAPACITY and seq <= cur_latest - K_CAPACITY:
            return None

        slot_idx = seq % K_CAPACITY
        if self._ring is not None:
            slot = self._ring.slots[slot_idx]
            g1 = int(slot.seq_guard)
            if (g1 & 1) != 0 or g1 != seq * 2:
                return None

            surf = slot.surface
            t_ref_ns = int(slot.t_ref_ns)
            flags = int(slot.flags)
            v_lidar_m_s = float(slot.v_lidar_m_s)
            inlier_ratio = float(slot.inlier_ratio)
            rmse_m = float(slot.rmse_m)
            solve_ms = float(slot.solve_ms)
            min_cor = float(surf.min_corridor_cor_m)
            min_clr = float(surf.min_corridor_clear_m)
            trav_c = int(surf.traversable_cells)
            haz_c = int(surf.hazard_cells)
            obs_c = int(surf.obstacle_cells)
            b_count = min(int(surf.boundary_count), K_MAX_BOUNDARY_PTS)

            cls_grid = np.frombuffer(surf.cls, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N)).copy()
            rough_grid = np.frombuffer(surf.roughness_mm, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N)).copy()
            z_grid = np.frombuffer(surf.z_mm, dtype=np.int16).reshape((K_GRID_N, K_GRID_N)).copy()
            if b_count > 0:
                b_xyz = np.frombuffer(surf.boundary_xyz, dtype=np.float32).reshape((K_MAX_BOUNDARY_PTS, 3))[:b_count].copy()
            else:
                b_xyz = np.zeros((0, 3), dtype=np.float32)

            g2 = int(slot.seq_guard)
            if g1 != g2 or g2 != seq * 2:
                return None
        else:
            # Read-only mmap fallback přes slice bytes -> ctypes copy
            slot_size = ctypes.sizeof(DeskewedScanSlotC)
            offset = 24 + slot_idx * slot_size
            raw_bytes = self._backing_buf[offset : offset + slot_size]
            g1 = int.from_bytes(raw_bytes[0:8], "little")
            if (g1 & 1) != 0 or g1 != seq * 2:
                return None
            slot = DeskewedScanSlotC.from_buffer_copy(raw_bytes)
            g2 = int.from_bytes(self._backing_buf[offset : offset + 8], "little")
            if g1 != g2 or g2 != seq * 2:
                return None

            surf = slot.surface
            t_ref_ns = int(slot.t_ref_ns)
            flags = int(slot.flags)
            v_lidar_m_s = float(slot.v_lidar_m_s)
            inlier_ratio = float(slot.inlier_ratio)
            rmse_m = float(slot.rmse_m)
            solve_ms = float(slot.solve_ms)
            min_cor = float(surf.min_corridor_cor_m)
            min_clr = float(surf.min_corridor_clear_m)
            trav_c = int(surf.traversable_cells)
            haz_c = int(surf.hazard_cells)
            obs_c = int(surf.obstacle_cells)
            b_count = min(int(surf.boundary_count), K_MAX_BOUNDARY_PTS)

            cls_grid = np.frombuffer(surf.cls, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N)).copy()
            rough_grid = np.frombuffer(surf.roughness_mm, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N)).copy()
            z_grid = np.frombuffer(surf.z_mm, dtype=np.int16).reshape((K_GRID_N, K_GRID_N)).copy()
            if b_count > 0:
                b_xyz = np.frombuffer(surf.boundary_xyz, dtype=np.float32).reshape((K_MAX_BOUNDARY_PTS, 3))[:b_count].copy()
            else:
                b_xyz = np.zeros((0, 3), dtype=np.float32)

        return DeskewedFrame(
            seq=seq,
            t_ref_ns=t_ref_ns,
            flags=flags,
            v_lidar_m_s=v_lidar_m_s,
            inlier_ratio=inlier_ratio,
            rmse_m=rmse_m,
            solve_ms=solve_ms,
            min_corridor_cor_m=min_cor,
            min_corridor_clear_m=min_clr,
            traversable_cells=trav_c,
            hazard_cells=haz_c,
            obstacle_cells=obs_c,
            cls_grid=cls_grid,
            roughness_mm=rough_grid,
            z_mm=z_grid,
            boundary_xyz=b_xyz,
        )

    def read_latest(self) -> Optional[DeskewedFrame]:
        for _ in range(3):
            seq = self.latest_seq()
            if seq <= 0:
                return None
            frame = self.read_slot(seq)
            if frame is not None:
                return frame
        return None


def init_test_shm_buffer() -> bytearray:
    """Alokuje a inicializuje prázdný buffer tvaru DeskewedLidarRingShmC pro testy."""
    buf = bytearray(ctypes.sizeof(DeskewedLidarRingShmC))
    ring = DeskewedLidarRingShmC.from_buffer(buf)
    ring.magic = K_DESKEW_MAGIC
    ring.version = K_SHM_VERSION
    ring.reserved_hdr = 0
    ring.write_seq = 0
    return buf


def write_test_slot(
    buf: bytearray,
    seq: int,
    cls_grid: np.ndarray,
    roughness_mm: Optional[np.ndarray] = None,
    min_corridor_cor_m: float = 10.0,
    min_corridor_clear_m: float = 10.0,
    t_ref_ns: int = 0,
    flags: int = 0,
    v_lidar_m_s: float = 0.0,
    boundary_xyz: Optional[np.ndarray] = None,
) -> None:
    """Zapíše testovací SurfacePatch do kruhového SHM bufferu podle seqlock protokolu."""
    ring = DeskewedLidarRingShmC.from_buffer(buf)
    slot = ring.slots[seq % K_CAPACITY]
    slot.seq_guard = seq * 2 - 1
    slot.t_ref_ns = int(t_ref_ns)
    slot.flags = int(flags)
    slot.v_lidar_m_s = float(v_lidar_m_s)
    slot.inlier_ratio = 0.92
    slot.rmse_m = 0.03
    slot.solve_ms = 4.5

    surf = slot.surface
    surf.resolution_m = K_CELL_SIZE_M
    surf.min_corridor_cor_m = float(min_corridor_cor_m)
    surf.min_corridor_clear_m = float(min_corridor_clear_m)

    cls_arr = np.asarray(cls_grid, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N))
    ctypes.memmove(surf.cls, cls_arr.ctypes.data, K_CELLS)

    if roughness_mm is not None:
        r_arr = np.asarray(roughness_mm, dtype=np.uint8).reshape((K_GRID_N, K_GRID_N))
        ctypes.memmove(surf.roughness_mm, r_arr.ctypes.data, K_CELLS)

    surf.traversable_cells = int(np.sum((cls_arr >= CellClass.SMOOTH) & (cls_arr <= CellClass.ROUGH)))
    surf.hazard_cells = int(np.sum((cls_arr == CellClass.STEP_HAZARD) | (cls_arr == CellClass.SLOPE_HAZARD) | (cls_arr == CellClass.NEGATIVE_DROP)))
    surf.obstacle_cells = int(np.sum((cls_arr == CellClass.OBSTACLE) | (cls_arr == CellClass.OVERHANG)))

    if boundary_xyz is not None and len(boundary_xyz) > 0:
        b = np.asarray(boundary_xyz, dtype=np.float32).reshape((-1, 3))[:K_MAX_BOUNDARY_PTS]
        surf.boundary_count = len(b)
        ctypes.memmove(surf.boundary_xyz, b.ctypes.data, len(b) * 12)
    else:
        surf.boundary_count = 0

    slot.seq_guard = seq * 2
    ring.write_seq = seq
