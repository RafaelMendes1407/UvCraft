//! Raster (bitmask) packing.
//!
//! The available rectangle is a grid of square cells. Each island is
//! conservatively rasterized (every cell its triangles touch is set), so
//! islands whose masks do not overlap never overlap in UV space. The grid
//! stores placed islands dilated by the padding (in cells); a new island's
//! undilated mask must not hit any set cell. Empty cells inside an island
//! (holes, concavities) stay free, so smaller islands can go there. Islands go
//! largest first, each at the position (and transform: rotation, optional
//! mirroring) with the lowest top edge, scanning bottom-left with word-level
//! bit tricks. The scale is the largest one where every island fits, found by
//! a coarse descent followed by a finer search.
//!
//! Several tiles (UDIM) can be used: an island that does not fit in the open
//! tiles goes to the next one (first fit), row-major with a column limit.
//! CPU hierarchical bitboard search is the default; set `UVCRAFT_GPU_PACK=1`
//! on native platforms to opt into wgpu compute fallback for large masks.

use std::collections::{BTreeMap, HashMap};

use glam::DVec2;
use rayon::prelude::*;
use uvcraft_core::{Cancelled, Progress};

mod gpu;

type MaskKey = (u16, u16, u64, u64);

/// Exact conservative Euclidean dilation kernel on a square cell grid.
pub(crate) struct DiskKernel {
    rad: usize,
    /// For `dy_abs in 0..=rad`, `Some(rx)` blocks `[x - rx ..= x + rx]` on rows `y ± dy_abs`.
    row_rx: Vec<Option<usize>>,
}

impl DiskKernel {
    fn new(pad: f64, cell: f64) -> Self {
        if !(pad > 0.0 && cell > 0.0) {
            return Self {
                rad: 0,
                row_rx: vec![Some(0)],
            };
        }
        let req = (pad / cell - 1e-6).max(0.0);
        let req_sq = req * req;
        let rad = (req - 1e-12).max(0.0).floor() as usize + 1;
        let mut row_rx = vec![None; rad + 1];
        for (dy, slot) in row_rx.iter_mut().enumerate() {
            let dy_gap = (dy.saturating_sub(1)) as f64;
            let dy_sq = dy_gap * dy_gap;
            let mut max_dx = None;
            for dx in 0..=rad {
                let dx_gap = (dx.saturating_sub(1)) as f64;
                if (dx == 0 && dy == 0) || dx_gap * dx_gap + dy_sq < req_sq {
                    max_dx = Some(dx);
                }
            }
            *slot = max_dx;
        }
        Self { rad, row_rx }
    }

    fn from_pad_cells(pad: usize) -> Self {
        Self {
            rad: pad,
            row_rx: vec![Some(pad); pad + 1],
        }
    }
}

fn shift_or_words(dst: &mut [u64], src: &[u64], shift: usize) {
    let w_off = shift / 64;
    let b_off = shift % 64;
    for (i, &v) in src.iter().enumerate() {
        if v == 0 {
            continue;
        }
        if w_off + i < dst.len() {
            dst[w_off + i] |= v << b_off;
        }
        if b_off > 0 && w_off + i + 1 < dst.len() {
            dst[w_off + i + 1] |= v >> (64 - b_off);
        }
    }
}

fn dilate_words(
    bits: &[u64],
    mw: usize,
    w: usize,
    h: usize,
    kernel: &DiskKernel,
) -> (usize, usize, Vec<u64>) {
    let rad = kernel.rad;
    let dw = w + 2 * rad;
    let dh = h + 2 * rad;
    let dmw = dw.div_ceil(64);
    let mut out = vec![0u64; dmw * dh];
    if dmw == 1 {
        for y in 0..h {
            let src_v = bits[y * mw];
            if src_v == 0 {
                continue;
            }
            for (dy, &opt_rx) in kernel.row_rx.iter().enumerate() {
                let Some(rx) = opt_rx else { continue };
                let mut v = src_v << (rad - rx);
                let mut span = 2 * rx;
                let mut step = 1;
                while step <= span {
                    v |= v << step;
                    span -= step;
                    step <<= 1;
                }
                if span > 0 {
                    v |= v << span;
                }
                out[y + rad - dy] |= v;
                out[y + rad + dy] |= v;
            }
        }
        return (dmw, dh, out);
    }

    let mut row_buf = vec![0u64; dmw];
    let mut scratch = vec![0u64; dmw];
    for y in 0..h {
        let src_row = &bits[y * mw..(y + 1) * mw];
        if src_row.iter().all(|&v| v == 0) {
            continue;
        }
        for (dy, &opt_rx) in kernel.row_rx.iter().enumerate() {
            let Some(rx) = opt_rx else { continue };
            row_buf.fill(0);
            shift_or_words(&mut row_buf, src_row, rad - rx);
            let mut span = 2 * rx;
            let mut step = 1;
            while step <= span {
                scratch.fill(0);
                shift_or_words(&mut scratch, &row_buf, step);
                for (d, &s) in row_buf.iter_mut().zip(&scratch) {
                    *d |= s;
                }
                span -= step;
                step <<= 1;
            }
            if span > 0 {
                scratch.fill(0);
                shift_or_words(&mut scratch, &row_buf, span);
                for (d, &s) in row_buf.iter_mut().zip(&scratch) {
                    *d |= s;
                }
            }
            let r_lo = y + rad - dy;
            let r_hi = y + rad + dy;
            for i in 0..dmw {
                let v = row_buf[i];
                out[r_lo * dmw + i] |= v;
                out[r_hi * dmw + i] |= v;
            }
        }
    }
    (dmw, dh, out)
}

/// An island in its packing frame (already oriented; any offset).
pub struct Shape {
    pub pts: Vec<DVec2>,
    pub tris: Vec<[u32; 3]>,
}

/// A rigid (or mirrored) transform tried for a shape:
/// optional mirroring in U, then a rotation by `angle` radians, then `quarter`
/// quarter turns counter-clockwise (exact).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Xform {
    pub quarter: u8,
    pub angle: f64,
    pub mirror: bool,
}

impl Xform {
    pub const IDENTITY: Xform = Xform {
        quarter: 0,
        angle: 0.0,
        mirror: false,
    };

    /// `k` quarter turns.
    pub fn quarter(k: u8) -> Xform {
        Xform {
            quarter: k,
            ..Xform::IDENTITY
        }
    }

    pub fn apply(&self, p: DVec2) -> DVec2 {
        let p = if self.mirror {
            DVec2::new(-p.x, p.y)
        } else {
            p
        };
        let p = if self.angle != 0.0 {
            DVec2::from_angle(self.angle).rotate(p)
        } else {
            p
        };
        rotate(p, self.quarter)
    }
}

/// Final UV of a point `p` of the shape: `xform.apply(p) * scale + offset`.
#[derive(Debug, Clone, Copy)]
pub struct Placement {
    pub xform: Xform,
    pub offset: DVec2,
    /// Tile index (row-major, see [`Params::cols`]).
    pub tile: usize,
}

/// Rotation by `k` quarter turns counter-clockwise.
pub fn rotate(p: DVec2, k: u8) -> DVec2 {
    match k % 4 {
        0 => p,
        1 => DVec2::new(-p.y, p.x),
        2 => -p,
        _ => DVec2::new(p.y, -p.x),
    }
}

fn bbox(points: impl Iterator<Item = DVec2>) -> (DVec2, DVec2) {
    points.fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| {
        (lo.min(p), hi.max(p))
    })
}

const EPS: f64 = 1e-9;

/// Separating-axis test of a triangle against the unit cell at (cx, cy).
fn tri_touches_cell(t: &[DVec2; 3], cx: usize, cy: usize) -> bool {
    let center = DVec2::new(cx as f64 + 0.5, cy as f64 + 0.5);
    for i in 0..3 {
        let e = t[(i + 1) % 3] - t[i];
        let n = DVec2::new(-e.y, e.x);
        if n == DVec2::ZERO {
            continue;
        }
        let d = t.map(|p| p.dot(n));
        let (lo, hi) = (d[0].min(d[1]).min(d[2]), d[0].max(d[1]).max(d[2]));
        let r = (0.5 + EPS) * (n.x.abs() + n.y.abs());
        let c = center.dot(n);
        if hi < c - r || lo > c + r {
            return false;
        }
    }
    true
}

/// Bitmask of one shape at one transform and scale.
struct Mask {
    w: usize,
    h: usize,
    /// Words per row of `bits`.
    mw: usize,
    bits: Vec<u64>,
    /// First set column of row 0 (the row is never empty).
    fx: usize,
    rad: usize,
    dmw: usize,
    dh: usize,
    /// Word-packed dilated mask, `(w + 2 rad) × (h + 2 rad)`.
    dilated_bits: Vec<u64>,
    mask_key: MaskKey,
    /// Up to 4 extreme corner/interior anchor cells `(ax, ay)` of `bits` for O(1) word prefiltering.
    anchors: [(usize, usize); 4],
    anchor_count: usize,
    /// Contiguous set-bit run length on row 0, and row/length of the widest contiguous set-bit run.
    row0_run: u16,
    max_run_row: usize,
    max_run_len: u16,
    /// Column, start row, and length of the longest contiguous vertical set-bit spine.
    vc_x: usize,
    vc_y0: usize,
    vc_len: usize,
    /// Shape bbox minimum after the transform, in UV (unscaled).
    lo: DVec2,
    xform: Xform,
}

impl Mask {
    #[allow(dead_code)]
    fn new(
        shape: &Shape,
        xform: Xform,
        scale: f64,
        cell: f64,
        pad: usize,
        dim: (usize, usize),
    ) -> Option<Mask> {
        let kernel = DiskKernel::from_pad_cells(pad);
        Self::new_with_kernel(shape, xform, scale, cell, &kernel, dim)
    }

    /// `None` when the shape does not fit in a `gx × gy` grid.
    fn new_with_kernel(
        shape: &Shape,
        xform: Xform,
        scale: f64,
        cell: f64,
        kernel: &DiskKernel,
        (gx, gy): (usize, usize),
    ) -> Option<Mask> {
        let pts: Vec<DVec2> = shape.pts.iter().map(|&p| xform.apply(p)).collect();
        let (lo, hi) = bbox(pts.iter().copied());
        let k = scale / cell;
        let ext = (hi - lo) * k;
        let w = ((ext.x - EPS).ceil().max(1.0)) as usize;
        let h = ((ext.y - EPS).ceil().max(1.0)) as usize;
        if w > gx || h > gy {
            return None;
        }
        let q: Vec<DVec2> = pts.iter().map(|&p| (p - lo) * k).collect();
        let mut cells = vec![false; w * h];
        let clamp = |v: f64, n: usize| (v.floor().max(0.0) as usize).min(n - 1);
        for t in &shape.tris {
            let t = t.map(|i| q[i as usize]);
            let (tlo, thi) = bbox(t.iter().copied());
            let (x0, x1) = (clamp(tlo.x - EPS, w), clamp(thi.x + EPS, w));
            let (y0, y1) = (clamp(tlo.y - EPS, h), clamp(thi.y + EPS, h));
            for cy in y0..=y1 {
                for cx in x0..=x1 {
                    if !cells[cy * w + cx] && tri_touches_cell(&t, cx, cy) {
                        cells[cy * w + cx] = true;
                    }
                }
            }
        }
        if shape.tris.is_empty() {
            for p in &q {
                cells[clamp(p.y, h) * w + clamp(p.x, w)] = true;
            }
        }
        // Trim empty rows/columns at the low side so row 0 is never empty
        // (keeps `fx` meaningful); rasterization can leave them only through
        // floating-point slack, so the high side is left alone.
        let first_row = (0..h).find(|&y| cells[y * w..(y + 1) * w].iter().any(|&c| c))?;
        let (cells, h) = if first_row > 0 {
            (cells[first_row * w..].to_vec(), h - first_row)
        } else {
            (cells, h)
        };
        let lo = lo + DVec2::new(0.0, first_row as f64 / k);

        let mw = w.div_ceil(64);
        let mut bits = vec![0u64; mw * h];
        for y in 0..h {
            for x in 0..w {
                if cells[y * w + x] {
                    bits[y * mw + x / 64] |= 1 << (x % 64);
                }
            }
        }
        let fx = (0..w).find(|&x| cells[x]).unwrap_or(0);
        let (dmw, dh, dilated_bits) = dilate_words(&bits, mw, w, h, kernel);
        let mut h1 = 0xcbf29ce484222325u64 ^ (w as u64);
        let mut h2 = 0x84222325cbf29ce4u64 ^ (h as u64);
        for &word in &bits {
            h1 = (h1 ^ word).wrapping_mul(0x100000001b3);
            h2 = (h2 ^ word.rotate_left(31)).wrapping_mul(0x9e3779b97f4a7c15);
        }
        let mask_key = (w as u16, h as u16, h1, h2);

        let mut anchors = [(0usize, 0usize); 4];
        let mut anchor_count = 0usize;
        if let Some(lx0) = (0..w).rev().find(|&x| cells[x])
            && lx0 != fx
        {
            anchors[anchor_count] = (lx0, 0);
            anchor_count += 1;
        }
        if h > 1 {
            let last = h - 1;
            if let Some(fxl) = (0..w).find(|&x| cells[last * w + x]) {
                anchors[anchor_count] = (fxl, last);
                anchor_count += 1;
                if let Some(lxl) = (0..w).rev().find(|&x| cells[last * w + x])
                    && lxl != fxl
                {
                    anchors[anchor_count] = (lxl, last);
                    anchor_count += 1;
                }
            }
        }
        if h >= 4 && anchor_count < 4 {
            let mid = h / 2;
            if let Some(mx) = (w / 2..w)
                .find(|&x| cells[mid * w + x])
                .or_else(|| (0..w / 2).rev().find(|&x| cells[mid * w + x]))
            {
                anchors[anchor_count] = (mx, mid);
                anchor_count += 1;
            }
        }

        let mut row0_run = 1usize;
        let mut max_run_len = 1usize;
        let mut max_run_row = 0usize;
        for ry in 0..h {
            let row_cells = &cells[ry * w..(ry + 1) * w];
            let mut run = 0usize;
            let mut row_best = 0usize;
            for &c in row_cells {
                if c {
                    run += 1;
                    if run > row_best {
                        row_best = run;
                    }
                } else {
                    run = 0;
                }
            }
            if ry == 0 {
                row0_run = row_best.max(1);
            }
            if row_best > max_run_len {
                max_run_len = row_best;
                max_run_row = ry;
            }
        }

        let mut vc_x = fx;
        let mut vc_y0 = 0usize;
        let mut vc_len = 1usize;
        if h >= 7 {
            for cx in 0..w {
                let mut run = 0usize;
                let mut run_start = 0usize;
                for cy in 0..h {
                    if cells[cy * w + cx] {
                        if run == 0 {
                            run_start = cy;
                        }
                        run += 1;
                        if run > vc_len {
                            vc_len = run;
                            vc_x = cx;
                            vc_y0 = run_start;
                        }
                    } else {
                        run = 0;
                    }
                }
            }
        }

        Some(Mask {
            w,
            h,
            mw,
            bits,
            fx,
            rad: kernel.rad,
            dmw,
            dh,
            dilated_bits,
            mask_key,
            anchors,
            anchor_count,
            row0_run: row0_run.min(u16::MAX as usize) as u16,
            max_run_row,
            max_run_len: max_run_len.min(u16::MAX as usize) as u16,
            vc_x,
            vc_y0,
            vc_len,
            lo,
            xform,
        })
    }
}

fn longest_zero_run(row: &[u64]) -> u16 {
    let mut cur = 0u32;
    let mut best = 0u32;
    for &w in row {
        if w == !0u64 {
            cur = 0;
            continue;
        }
        if w == 0 {
            cur += 64;
            if cur > best {
                best = cur;
            }
            continue;
        }
        let low_free = w.trailing_zeros();
        cur += low_free;
        if cur > best {
            best = cur;
        }
        let high_free = w.leading_zeros();
        let mut pos = low_free + (w >> low_free).trailing_ones();
        let limit = 64 - high_free;
        while pos < limit {
            let zrun = (w >> pos).trailing_zeros();
            if zrun > best {
                best = zrun;
            }
            pos += zrun;
            pos += (w >> pos).trailing_ones();
        }
        cur = high_free;
        if cur > best {
            best = cur;
        }
    }
    best.min(u16::MAX as u32) as u16
}

#[inline]
fn shifted_occ_word(arow: &[u64], gw: usize, start_col: isize) -> u64 {
    if start_col >= 0 {
        let sc = start_col as usize;
        let aw = sc / 64;
        let ash = sc % 64;
        let lo_w = if aw < gw { arow[aw] >> ash } else { !0u64 };
        if ash > 0 {
            let hi_w = if aw + 1 < gw {
                arow[aw + 1] << (64 - ash)
            } else {
                !0u64 << (64 - ash)
            };
            lo_w | hi_w
        } else {
            lo_w
        }
    } else {
        let lsh = (-start_col) as usize;
        if lsh < 64 { arow[0] << lsh } else { 0 }
    }
}

#[derive(Clone)]
struct Grid {
    gx: usize,
    gy: usize,
    gw: usize,
    bits: Vec<u64>,
    /// For `gw <= 64`: bit `wi` is 1 iff `bits[y * gw + wi] != !0u64`.
    row_free_words: Vec<u64>,
    /// For `gw <= 64`: bitwise OR of `row_free_words` over blocks of 32 rows.
    super_free: Vec<u64>,
    /// Bitwise OR of `bits` across aligned 4-row and 8-row bands (wipes out shallow pockets for tall masks).
    nb4: usize,
    band4_occ: Vec<u64>,
    band4_free_words: Vec<u64>,
    nb8: usize,
    band8_occ: Vec<u64>,
    band8_free_words: Vec<u64>,
    /// Upper bound on longest contiguous free (0-bit) run on row `y`.
    row_max_run: Vec<u16>,
    /// Maximum of `row_max_run` over blocks of 32 rows.
    super_max_run: Vec<u16>,
    first_open_row: usize,
}

impl Grid {
    fn new((gx, gy): (usize, usize)) -> Grid {
        let gw = gx.div_ceil(64);
        let mut bits = vec![0u64; gw * gy];
        let nb4 = gy / 4;
        let nb8 = gy / 8;
        let mut band4_occ = vec![0u64; gw * nb4];
        let mut band8_occ = vec![0u64; gw * nb8];
        if gx % 64 != 0 {
            let tail = !0u64 << (gx % 64);
            for y in 0..gy {
                bits[y * gw + gw - 1] = tail;
            }
            for b in 0..nb4 {
                band4_occ[b * gw + gw - 1] = tail;
            }
            for b in 0..nb8 {
                band8_occ[b * gw + gw - 1] = tail;
            }
        }
        let init_mask = if gw <= 64 {
            if gw == 64 { !0u64 } else { (1u64 << gw) - 1 }
        } else {
            0
        };
        let row_free_words = if gw <= 64 {
            vec![init_mask; gy]
        } else {
            Vec::new()
        };
        let super_free = if gw <= 64 {
            vec![init_mask; gy.div_ceil(32)]
        } else {
            Vec::new()
        };
        let band4_free_words = if gw <= 64 {
            vec![init_mask; nb4]
        } else {
            Vec::new()
        };
        let band8_free_words = if gw <= 64 {
            vec![init_mask; nb8]
        } else {
            Vec::new()
        };
        let init_run = gx.min(u16::MAX as usize) as u16;
        let row_max_run = vec![init_run; gy];
        let super_max_run = vec![init_run; gy.div_ceil(32)];
        Grid {
            gx,
            gy,
            gw,
            bits,
            row_free_words,
            super_free,
            nb4,
            band4_occ,
            band4_free_words,
            nb8,
            band8_occ,
            band8_free_words,
            row_max_run,
            super_max_run,
            first_open_row: 0,
        }
    }

    fn rebuild_free_index(&mut self) {
        self.first_open_row = 0;
        for y in 0..self.gy {
            let row = &self.bits[y * self.gw..(y + 1) * self.gw];
            self.row_max_run[y] = longest_zero_run(row);
        }
        for (sb, slot) in self.super_max_run.iter_mut().enumerate() {
            let y0 = sb << 5;
            let y1 = (y0 + 32).min(self.gy);
            *slot = self.row_max_run[y0..y1].iter().copied().max().unwrap_or(0);
        }
        self.band4_occ.fill(0);
        for b in 0..self.nb4 {
            let dst = &mut self.band4_occ[b * self.gw..(b + 1) * self.gw];
            for r in (b * 4)..(b * 4 + 4) {
                let src = &self.bits[r * self.gw..(r + 1) * self.gw];
                for (d, &s) in dst.iter_mut().zip(src) {
                    *d |= s;
                }
            }
        }
        self.band8_occ.fill(0);
        for b in 0..self.nb8 {
            let dst = &mut self.band8_occ[b * self.gw..(b + 1) * self.gw];
            for r in (b * 8)..(b * 8 + 8) {
                let src = &self.bits[r * self.gw..(r + 1) * self.gw];
                for (d, &s) in dst.iter_mut().zip(src) {
                    *d |= s;
                }
            }
        }
        if self.gw <= 64 {
            for y in 0..self.gy {
                let row = &self.bits[y * self.gw..(y + 1) * self.gw];
                let mut rfw = 0u64;
                for (wi, &w) in row.iter().enumerate() {
                    if w != !0u64 {
                        rfw |= 1u64 << wi;
                    }
                }
                self.row_free_words[y] = rfw;
            }
            for (sb, slot) in self.super_free.iter_mut().enumerate() {
                let y0 = sb << 5;
                let y1 = (y0 + 32).min(self.gy);
                let mut sf = 0u64;
                for &rw in &self.row_free_words[y0..y1] {
                    sf |= rw;
                }
                *slot = sf;
            }
            for b in 0..self.nb4 {
                let brow = &self.band4_occ[b * self.gw..(b + 1) * self.gw];
                let mut mask = 0u64;
                for (wi, &w) in brow.iter().enumerate() {
                    if w != !0u64 {
                        mask |= 1u64 << wi;
                    }
                }
                self.band4_free_words[b] = mask;
            }
            for b in 0..self.nb8 {
                let brow = &self.band8_occ[b * self.gw..(b + 1) * self.gw];
                let mut mask = 0u64;
                for (wi, &w) in brow.iter().enumerate() {
                    if w != !0u64 {
                        mask |= 1u64 << wi;
                    }
                }
                self.band8_free_words[b] = mask;
            }
            while self.first_open_row < self.gy && self.row_free_words[self.first_open_row] == 0 {
                self.first_open_row += 1;
            }
        } else {
            while self.first_open_row < self.gy && self.row_max_run[self.first_open_row] == 0 {
                self.first_open_row += 1;
            }
        }
    }

    fn fits(&self, m: &Mask, x: usize, y: usize) -> bool {
        let (base, sh) = (x / 64, x % 64);
        for r in 0..m.h {
            let row = &self.bits[(y + r) * self.gw..(y + r + 1) * self.gw];
            for i in 0..m.mw {
                let v = m.bits[r * m.mw + i];
                if v == 0 {
                    continue;
                }
                if row[base + i] & (v << sh) != 0 {
                    return false;
                }
                if sh > 0 && base + i + 1 < self.gw && row[base + i + 1] & (v >> (64 - sh)) != 0 {
                    return false;
                }
            }
        }
        true
    }

    /// Lowest position (by top edge).
    #[allow(dead_code)]
    fn find(&self, m: &Mask) -> Option<(usize, usize)> {
        if gpu::eligible(self, m) {
            match self.find_cpu_budget_from(m, self.first_open_row, 2048) {
                Ok(result) => return result,
                Err(()) => return gpu::find(self, m).unwrap_or_else(|| self.find_cpu(m)),
            }
        }
        self.find_cpu(m)
    }

    fn find_from(&self, m: &Mask, start_y: usize) -> Option<(usize, usize)> {
        let y0 = start_y.max(self.first_open_row);
        if gpu::eligible(self, m) {
            match self.find_cpu_budget_from(m, y0, 2048) {
                Ok(result) => return result,
                Err(()) => return gpu::find(self, m).unwrap_or_else(|| self.find_cpu_from(m, y0)),
            }
        }
        self.find_cpu_from(m, y0)
    }

    fn find_cpu(&self, m: &Mask) -> Option<(usize, usize)> {
        self.find_cpu_from(m, self.first_open_row)
    }

    fn find_cpu_from(&self, m: &Mask, start_y: usize) -> Option<(usize, usize)> {
        self.find_cpu_budget_from(m, start_y, usize::MAX)
            .expect("unbounded search")
    }

    #[allow(dead_code)]
    fn find_cpu_budget(&self, m: &Mask, budget: usize) -> Result<Option<(usize, usize)>, ()> {
        self.find_cpu_budget_from(m, self.first_open_row, budget)
    }

    /// Scan cheap candidates first; return `Err` when enough expensive fit
    /// checks have failed that a parallel GPU search is worthwhile.
    fn find_cpu_budget_from(
        &self,
        m: &Mask,
        start_y: usize,
        budget: usize,
    ) -> Result<Option<(usize, usize)>, ()> {
        if m.w > self.gx || m.h > self.gy {
            return Ok(None);
        }
        let max_y = self.gy - m.h;
        if start_y > max_y {
            return Ok(None);
        }
        let mut checks = 0;
        let max_x = self.gx - m.w;
        let (a, b) = (m.fx, m.fx + max_x);
        let (w0, w1) = (a / 64, b / 64);
        let mr_y = m.max_run_row;
        let mr_len = m.max_run_len;
        let r0_len = m.row0_run;
        if self.gw <= 64 {
            let hi_mask = if w1 >= 63 {
                !0u64
            } else {
                (1u64 << (w1 + 1)) - 1
            };
            let span_mask = hi_mask & (!0u64 << w0);
            let vc_span_mask = if m.vc_len >= 7 {
                let vw0 = m.vc_x / 64;
                let vw1 = (m.vc_x + max_x) / 64;
                let vhi = if vw1 >= 63 {
                    !0u64
                } else {
                    (1u64 << (vw1 + 1)) - 1
                };
                vhi & (!0u64 << vw0)
            } else {
                0
            };
            let mut y = start_y;
            while y <= max_y {
                if m.vc_len >= 15 {
                    let b8 = (y + m.vc_y0 + 7) >> 3;
                    if self.band8_free_words[b8] & vc_span_mask == 0 {
                        y = (b8 << 3) + 1 - m.vc_y0;
                        continue;
                    }
                } else if m.vc_len >= 7 {
                    let b4 = (y + m.vc_y0 + 3) >> 2;
                    if self.band4_free_words[b4] & vc_span_mask == 0 {
                        y = (b4 << 2) + 1 - m.vc_y0;
                        continue;
                    }
                }
                let gy = y + mr_y;
                if self.super_max_run[gy >> 5] < mr_len {
                    y = (((gy >> 5) + 1) << 5) - mr_y;
                    continue;
                }
                if self.super_max_run[y >> 5] < r0_len || self.super_free[y >> 5] & span_mask == 0 {
                    y = ((y >> 5) + 1) << 5;
                    continue;
                }
                if self.row_max_run[gy] < mr_len || self.row_max_run[y] < r0_len {
                    y += 1;
                    continue;
                }
                let mut wbits = self.row_free_words[y] & span_mask;
                if wbits == 0 {
                    y += 1;
                    continue;
                }
                let row = &self.bits[y * self.gw..(y + 1) * self.gw];
                let vband = if m.vc_len >= 15 {
                    let b8 = (y + m.vc_y0 + 7) >> 3;
                    Some(&self.band8_occ[b8 * self.gw..(b8 + 1) * self.gw])
                } else if m.vc_len >= 7 {
                    let b4 = (y + m.vc_y0 + 3) >> 2;
                    Some(&self.band4_occ[b4 * self.gw..(b4 + 1) * self.gw])
                } else {
                    None
                };
                while wbits != 0 {
                    let wi = wbits.trailing_zeros() as usize;
                    wbits &= wbits - 1;
                    let mut free = !row[wi];
                    if wi == w0 {
                        free &= !0u64 << (a % 64);
                    }
                    if wi == w1 && b % 64 != 63 {
                        free &= (1u64 << (b % 64 + 1)) - 1;
                    }
                    if free == 0 {
                        continue;
                    }
                    if let Some(brow) = vband {
                        let vcol = (wi * 64) as isize + m.vc_x as isize - m.fx as isize;
                        free &= !shifted_occ_word(brow, self.gw, vcol);
                        if free == 0 {
                            continue;
                        }
                    }
                    for &(ax, ay) in &m.anchors[..m.anchor_count] {
                        let arow = &self.bits[(y + ay) * self.gw..(y + ay + 1) * self.gw];
                        let start_col = (wi * 64) as isize + ax as isize - m.fx as isize;
                        free &= !shifted_occ_word(arow, self.gw, start_col);
                        if free == 0 {
                            break;
                        }
                    }
                    while free != 0 {
                        let x = wi * 64 + free.trailing_zeros() as usize - m.fx;
                        if checks >= budget {
                            return Err(());
                        }
                        checks += 1;
                        if self.fits(m, x, y) {
                            return Ok(Some((x, y)));
                        }
                        free &= free - 1;
                    }
                }
                y += 1;
            }
            return Ok(None);
        }
        let mut y = start_y;
        while y <= max_y {
            let gy = y + mr_y;
            if self.super_max_run[gy >> 5] < mr_len {
                y = (((gy >> 5) + 1) << 5) - mr_y;
                continue;
            }
            if self.super_max_run[y >> 5] < r0_len {
                y = ((y >> 5) + 1) << 5;
                continue;
            }
            if self.row_max_run[gy] < mr_len || self.row_max_run[y] < r0_len {
                y += 1;
                continue;
            }
            // Candidates: cells of row y that are free under the mask's first cell.
            let row = &self.bits[y * self.gw..(y + 1) * self.gw];
            for (wi, &word) in row.iter().enumerate().take(w1 + 1).skip(w0) {
                let mut free = !word;
                if wi == a / 64 {
                    free &= !0u64 << (a % 64);
                }
                if wi == b / 64 && b % 64 != 63 {
                    free &= (1u64 << (b % 64 + 1)) - 1;
                }
                if free == 0 {
                    continue;
                }
                // Bitboard prefilter: test all 64 candidate x positions against extreme anchors in O(1).
                for &(ax, ay) in &m.anchors[..m.anchor_count] {
                    let arow = &self.bits[(y + ay) * self.gw..(y + ay + 1) * self.gw];
                    let start_col = (wi * 64) as isize + ax as isize - m.fx as isize;
                    let occ = if start_col >= 0 {
                        let sc = start_col as usize;
                        let aw = sc / 64;
                        let ash = sc % 64;
                        let lo_w = if aw < self.gw { arow[aw] >> ash } else { !0u64 };
                        if ash > 0 {
                            let hi_w = if aw + 1 < self.gw {
                                arow[aw + 1] << (64 - ash)
                            } else {
                                !0u64 << (64 - ash)
                            };
                            lo_w | hi_w
                        } else {
                            lo_w
                        }
                    } else {
                        let lsh = (-start_col) as usize;
                        if lsh < 64 { arow[0] << lsh } else { 0 }
                    };
                    free &= !occ;
                    if free == 0 {
                        break;
                    }
                }
                while free != 0 {
                    let x = wi * 64 + free.trailing_zeros() as usize - m.fx;
                    if checks >= budget {
                        return Err(());
                    }
                    checks += 1;
                    if self.fits(m, x, y) {
                        return Ok(Some((x, y)));
                    }
                    free &= free - 1;
                }
            }
            y += 1;
        }
        Ok(None)
    }

    #[allow(dead_code)]
    fn insert(&mut self, m: &Mask, x: usize, y: usize, _pad: usize) {
        self.insert_mask(m, x, y);
    }

    fn insert_mask(&mut self, m: &Mask, x: usize, y: usize) {
        let rad = m.rad;
        for dy in 0..m.dh {
            let Some(gy) = (y + dy).checked_sub(rad).filter(|&v| v < self.gy) else {
                continue;
            };
            let row = &mut self.bits[gy * self.gw..(gy + 1) * self.gw];
            let drow = &m.dilated_bits[dy * m.dmw..(dy + 1) * m.dmw];
            let (w_lo, w_hi) = if x >= rad {
                let x0 = x - rad;
                let base = x0 / 64;
                let sh = x0 % 64;
                for (i, &v) in drow.iter().enumerate() {
                    if v == 0 {
                        continue;
                    }
                    if base + i < self.gw {
                        row[base + i] |= v << sh;
                    }
                    if sh > 0 && base + i + 1 < self.gw {
                        row[base + i + 1] |= v >> (64 - sh);
                    }
                }
                (
                    base.min(self.gw),
                    (base + m.dmw + usize::from(sh > 0)).min(self.gw),
                )
            } else {
                let drop = rad - x;
                let drop_words = drop / 64;
                let drop_bits = drop % 64;
                let mut hi = 0usize;
                for i in drop_words..m.dmw {
                    let dst = i - drop_words;
                    if dst >= self.gw {
                        break;
                    }
                    let mut v = drow[i] >> drop_bits;
                    if drop_bits > 0 && i + 1 < m.dmw {
                        v |= drow[i + 1] << (64 - drop_bits);
                    }
                    row[dst] |= v;
                    hi = dst + 1;
                }
                (0, hi)
            };
            if w_lo < w_hi {
                let new_run = longest_zero_run(row);
                let old_run = self.row_max_run[gy];
                if new_run != old_run {
                    self.row_max_run[gy] = new_run;
                    let sb = gy >> 5;
                    if old_run >= self.super_max_run[sb] && new_run < old_run {
                        let y0 = sb << 5;
                        let y1 = (y0 + 32).min(self.gy);
                        self.super_max_run[sb] =
                            self.row_max_run[y0..y1].iter().copied().max().unwrap_or(0);
                    }
                }
                if self.gw <= 64 {
                    let mut rfw = self.row_free_words[gy];
                    for (wi, &w) in row.iter().enumerate().take(w_hi).skip(w_lo) {
                        if w == !0u64 {
                            rfw &= !(1u64 << wi);
                        }
                    }
                    if rfw != self.row_free_words[gy] {
                        self.row_free_words[gy] = rfw;
                        let sb = gy >> 5;
                        let y0 = sb << 5;
                        let y1 = (y0 + 32).min(self.gy);
                        let mut sf = 0u64;
                        for &rw in &self.row_free_words[y0..y1] {
                            sf |= rw;
                        }
                        self.super_free[sb] = sf;
                    }
                    let b4 = gy >> 2;
                    if b4 < self.nb4 {
                        let brow = &mut self.band4_occ[b4 * self.gw..(b4 + 1) * self.gw];
                        let mut bfw = self.band4_free_words[b4];
                        for wi in w_lo..w_hi {
                            brow[wi] |= row[wi];
                            if brow[wi] == !0u64 {
                                bfw &= !(1u64 << wi);
                            }
                        }
                        self.band4_free_words[b4] = bfw;
                    }
                    let b8 = gy >> 3;
                    if b8 < self.nb8 {
                        let brow = &mut self.band8_occ[b8 * self.gw..(b8 + 1) * self.gw];
                        let mut bfw = self.band8_free_words[b8];
                        for wi in w_lo..w_hi {
                            brow[wi] |= row[wi];
                            if brow[wi] == !0u64 {
                                bfw &= !(1u64 << wi);
                            }
                        }
                        self.band8_free_words[b8] = bfw;
                    }
                }
            }
        }
        if self.gw <= 64 {
            while self.first_open_row < self.gy && self.row_free_words[self.first_open_row] == 0 {
                self.first_open_row += 1;
            }
        } else {
            while self.first_open_row < self.gy && self.row_max_run[self.first_open_row] == 0 {
                self.first_open_row += 1;
            }
        }
    }
}

/// How hard the scale search works (see [`pack`]).
///
/// Legacy coarse/refine fields remain public for API compatibility; `fine_step`
/// controls the relative tolerance and binary-search refinement depth on the
/// target grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Effort {
    /// Legacy coarse-round budget (retained for public struct compatibility).
    pub coarse_trials: usize,
    pub coarse_ratio: f64,
    /// Legacy intermediate refinement budget.
    pub refine_trials: usize,
    /// Legacy fine-step range.
    pub fine_range: (i32, i32),
    /// Relative scale tolerance target (`<= 0.006`: High, `<= 0.012`: Normal, else Low).
    pub fine_step: f64,
}

impl Effort {
    pub const NORMAL: Effort = Effort {
        coarse_trials: 16,
        coarse_ratio: 0.92,
        refine_trials: 12,
        fine_range: (-2, 9),
        fine_step: 0.01,
    };
}

/// Where and how to pack.
#[derive(Debug, Clone)]
pub struct Params {
    /// Lower-left corner of the usable area of tile 0 (margin included).
    pub origin: DVec2,
    /// Usable size of one tile's area.
    pub size: DVec2,
    /// Padding between islands, in UV units.
    pub pad: f64,
    /// Grid cells along the longest side of `size`.
    pub cells: usize,
    /// Transforms tried for each island, in order of preference.
    pub xforms: Vec<Xform>,
    pub max_scale: f64,
    /// Maximum number of tiles (1: single tile).
    pub max_tiles: usize,
    /// Tiles per row: tile `t` is offset by `(t % cols, t / cols)` UV units.
    pub cols: usize,
    pub effort: Effort,
    /// 0: area, 1: longest dimension, 2: perimeter.
    pub order_mode: u64,
}

impl Params {
    pub fn tile_offset(&self, t: usize) -> DVec2 {
        let cols = self.cols.max(1);
        DVec2::new((t % cols) as f64, (t / cols) as f64)
    }
}

/// Result of [`pack`].
#[derive(Debug, Clone)]
pub struct Packed {
    pub scale: f64,
    pub placements: Vec<Placement>,
    pub tiles_used: usize,
}

struct Setup<'a> {
    shapes: &'a [Shape],
    order: Vec<usize>,
    params: &'a Params,
    /// Grids with the obstacles already in, per (grid size, tile).
    bases: BTreeMap<(usize, usize), Grid>,
}

#[allow(dead_code)]
fn pad_cells(pad: f64, cell: f64) -> usize {
    if pad > 0.0 {
        (pad / cell - EPS).ceil() as usize
    } else {
        0
    }
}

/// Grid dimensions for `g` cells along the longest side, and the cell size.
fn dims(size: DVec2, g: usize) -> ((usize, usize), f64) {
    let cell = size.max_element() / g as f64;
    let n = |s: f64| {
        if s == size.max_element() {
            g
        } else {
            ((s / cell + EPS).floor() as usize).clamp(1, g)
        }
    };
    ((n(size.x), n(size.y)), cell)
}

/// A grid with fixed triangles (absolute UVs) rasterized and dilated by the
/// padding, like placed islands. `origin` is the grid's lower-left corner.
fn obstacle_grid(
    (gx, gy): (usize, usize),
    cell: f64,
    origin: DVec2,
    pad: f64,
    obstacles: &[[DVec2; 3]],
) -> Grid {
    let mut cells = vec![false; gx * gy];
    let (fx, fy) = (gx as f64, gy as f64);
    for t in obstacles {
        let q = t.map(|p| (p - origin) / cell);
        let (lo, hi) = bbox(q.iter().copied());
        if hi.x < 0.0 || hi.y < 0.0 || lo.x >= fx || lo.y >= fy {
            continue;
        }
        let clamp = |v: f64, n: usize| (v.floor().max(0.0) as usize).min(n - 1);
        for cy in clamp(lo.y - EPS, gy)..=clamp(hi.y + EPS, gy) {
            for cx in clamp(lo.x - EPS, gx)..=clamp(hi.x + EPS, gx) {
                if !cells[cy * gx + cx] && tri_touches_cell(&q, cx, cy) {
                    cells[cy * gx + cx] = true;
                }
            }
        }
    }
    let mw = gx.div_ceil(64);
    let mut bits = vec![0u64; mw * gy];
    for y in 0..gy {
        for x in 0..gx {
            if cells[y * gx + x] {
                bits[y * mw + x / 64] |= 1 << (x % 64);
            }
        }
    }
    let kernel = DiskKernel::new(pad, cell);
    let (dmw, _dh, dilated_bits) = dilate_words(&bits, mw, gx, gy, &kernel);
    let rad = kernel.rad;
    let mut grid = Grid::new((gx, gy));
    let drop_words = rad / 64;
    let drop_bits = rad % 64;
    for y in 0..gy {
        let drow = &dilated_bits[(y + rad) * dmw..(y + rad + 1) * dmw];
        let row = &mut grid.bits[y * grid.gw..(y + 1) * grid.gw];
        for (dst, slot) in row.iter_mut().enumerate().take(grid.gw) {
            let src_i = dst + drop_words;
            if src_i >= dmw {
                break;
            }
            let mut v = drow[src_i] >> drop_bits;
            if drop_bits > 0 && src_i + 1 < dmw {
                v |= drow[src_i + 1] << (64 - drop_bits);
            }
            *slot |= v;
        }
        if gx % 64 != 0 {
            row[grid.gw - 1] |= !0u64 << (gx % 64);
        }
    }
    grid.rebuild_free_index();
    grid
}

/// Tiles whose area the obstacles may touch (a superset), always with tile 0.
fn obstacle_tiles(p: &Params, obstacles: &[[DVec2; 3]]) -> Vec<usize> {
    let mut tiles = std::collections::BTreeSet::from([0]);
    let cols = p.cols.max(1);
    let rows = p.max_tiles.div_ceil(cols);
    for t in obstacles {
        let (lo, hi) = bbox(t.iter().map(|&q| q - p.origin));
        if hi.x < 0.0 || hi.y < 0.0 {
            continue;
        }
        // Tile (c, r) spans [c, c + size.x] × [r, r + size.y] around `origin`.
        let c0 = (lo.x - p.size.x).floor().max(0.0) as usize;
        let r0 = (lo.y - p.size.y).floor().max(0.0) as usize;
        let c1 = (hi.x.floor() as usize).min(cols - 1);
        let r1 = (hi.y.floor() as usize).min(rows.saturating_sub(1));
        for r in r0..=r1 {
            for c in c0..=c1 {
                let i = r * cols + c;
                if i < p.max_tiles {
                    tiles.insert(i);
                }
            }
        }
    }
    tiles.into_iter().collect()
}

impl Setup<'_> {
    /// Places every shape at `scale` on grids of `g` cells along the longest
    /// side, or `None` if one does not fit in the allowed tiles.
    fn attempt(&self, scale: f64, g: usize) -> Option<(Vec<Placement>, usize)> {
        let p = self.params;
        let (dim, cell) = dims(p.size, g);
        let kernel = DiskKernel::new(p.pad, cell);
        let base = |t: usize| {
            self.bases
                .get(&(g, t))
                .map_or_else(|| (Grid::new(dim), false), |b| (b.clone(), true))
        };
        // Precompute masks across all shapes in one parallel batch (avoids 6000+ Rayon barriers).
        let all_masks: Vec<Vec<Mask>> = self
            .order
            .par_iter()
            .map(|&i| {
                p.xforms
                    .iter()
                    .filter_map(|&xf| {
                        Mask::new_with_kernel(&self.shapes[i], xf, scale, cell, &kernel, dim)
                    })
                    .collect()
            })
            .collect();
        if all_masks.iter().any(Vec::is_empty) {
            return None;
        }

        let mut grids: Vec<Grid> = Vec::new();
        let mut cursors: Vec<HashMap<MaskKey, usize>> = Vec::new();
        let mut out = vec![
            Placement {
                xform: Xform::IDENTITY,
                offset: DVec2::ZERO,
                tile: 0,
            };
            self.shapes.len()
        ];
        for (&i, masks) in self.order.iter().zip(&all_masks) {
            let mut t = 0;
            let (t, m, (x, y)) = loop {
                let mut fresh = false;
                if t == grids.len() {
                    if t >= p.max_tiles {
                        return None;
                    }
                    let (grid, has_obstacles) = base(t);
                    grids.push(grid);
                    cursors.push(HashMap::new());
                    fresh = !has_obstacles;
                }
                let grid = &grids[t];
                let cache = &mut cursors[t];
                let mut best: Option<(&Mask, (usize, usize))> = None;
                for m in masks {
                    let start_y = cache
                        .get(&m.mask_key)
                        .copied()
                        .unwrap_or(0)
                        .max(grid.first_open_row);
                    // If even starting at `start_y` cannot beat `best`'s top edge, skip this transform!
                    if let Some((bm, (_, by))) = best
                        && start_y + m.h >= by + bm.h
                    {
                        continue;
                    }
                    let found = grid.find_from(m, start_y);
                    cache.insert(m.mask_key, found.map_or(grid.gy, |(_, fy)| fy));
                    if let Some(xy) = found
                        && best.is_none_or(|(bm, (_, by))| xy.1 + m.h < by + bm.h)
                    {
                        best = Some((m, xy));
                        if xy.1 == grid.first_open_row && m.h == 1 {
                            break;
                        }
                    }
                }
                if let Some((m, xy)) = best {
                    break (t, m, xy);
                }
                if fresh {
                    // Does not fit even in an empty tile.
                    return None;
                }
                t += 1;
            };
            grids[t].insert_mask(m, x, y);
            let corner = p.origin + p.tile_offset(t) + DVec2::new(x as f64, y as f64) * cell;
            out[i] = Placement {
                xform: m.xform,
                offset: corner - m.lo * scale,
                tile: t,
            };
        }
        Some((out, grids.len()))
    }
}

impl Setup<'_> {
    async fn attempt_async(
        &self,
        scale: f64,
        g: usize,
        finder: Option<&gpu::Finder>,
    ) -> Option<(Vec<Placement>, usize)> {
        let p = self.params;
        let (dim, cell) = dims(p.size, g);
        let kernel = DiskKernel::new(p.pad, cell);
        let all_masks: Vec<Vec<Mask>> = self
            .order
            .par_iter()
            .map(|&i| {
                p.xforms
                    .iter()
                    .filter_map(|&xf| {
                        Mask::new_with_kernel(&self.shapes[i], xf, scale, cell, &kernel, dim)
                    })
                    .collect()
            })
            .collect();
        if all_masks.iter().any(Vec::is_empty) {
            return None;
        }
        let mut grids = Vec::<Grid>::new();
        let mut cursors: Vec<HashMap<MaskKey, usize>> = Vec::new();
        let mut out = vec![
            Placement {
                xform: Xform::IDENTITY,
                offset: DVec2::ZERO,
                tile: 0,
            };
            self.shapes.len()
        ];
        for (&i, masks) in self.order.iter().zip(&all_masks) {
            let mut t = 0;
            let (t, m, (x, y)) = loop {
                let mut fresh = false;
                if t == grids.len() {
                    if t >= p.max_tiles {
                        return None;
                    }
                    let (grid, has_obstacles) = self
                        .bases
                        .get(&(g, t))
                        .map_or_else(|| (Grid::new(dim), false), |b| (b.clone(), true));
                    grids.push(grid);
                    cursors.push(HashMap::new());
                    fresh = !has_obstacles;
                }
                let grid = &grids[t];
                let cache = &mut cursors[t];
                let mut best: Option<(&Mask, (usize, usize))> = None;
                for mask in masks {
                    let start_y = cache
                        .get(&mask.mask_key)
                        .copied()
                        .unwrap_or(0)
                        .max(grid.first_open_row);
                    if let Some((bm, (_, by))) = best
                        && start_y + mask.h >= by + bm.h
                    {
                        continue;
                    }
                    let xy =
                        if let Some(finder) = finder.filter(|_| gpu::eligible_async(grid, mask)) {
                            match grid.find_cpu_budget_from(mask, start_y, 2048) {
                                Ok(xy) => xy,
                                Err(()) => finder
                                    .find_async(grid, mask)
                                    .await
                                    .unwrap_or_else(|_| grid.find_cpu_from(mask, start_y)),
                            }
                        } else {
                            grid.find_cpu_from(mask, start_y)
                        };
                    cache.insert(mask.mask_key, xy.map_or(grid.gy, |(_, fy)| fy));
                    if let Some(xy) = xy
                        && best.is_none_or(|(bm, (_, by))| xy.1 + mask.h < by + bm.h)
                    {
                        best = Some((mask, xy));
                        if xy.1 == grid.first_open_row && mask.h == 1 {
                            break;
                        }
                    }
                }
                if let Some((m, xy)) = best {
                    break (t, m, xy);
                }
                if fresh {
                    return None;
                }
                t += 1;
            };
            grids[t].insert_mask(m, x, y);
            let corner = p.origin + p.tile_offset(t) + DVec2::new(x as f64, y as f64) * cell;
            out[i] = Placement {
                xform: m.xform,
                offset: corner - m.lo * scale,
                tile: t,
            };
        }
        Some((out, grids.len()))
    }
}

/// Packs `shapes` into the rectangle `origin + [0, size]` (repeated per tile),
/// around fixed `obstacles` (triangles in absolute UVs), with a uniform scale
/// of at most `max_scale`. Returns the scale and one placement per shape, or
/// `None` if nothing fits even at a tiny scale.
pub fn pack(shapes: &[Shape], obstacles: &[[DVec2; 3]], p: &Params) -> Option<Packed> {
    pack_with_progress(shapes, obstacles, p, &Progress::default())
        .expect("default progress cannot be cancelled")
}

/// Raster scale search with checkpoints between each batch of trial scales.
/// `total = 0` denotes an indeterminate number of search batches.
pub fn pack_with_progress(
    shapes: &[Shape],
    obstacles: &[[DVec2; 3]],
    p: &Params,
    progress: &Progress,
) -> Result<Option<Packed>, Cancelled> {
    progress.check()?;
    let mut area = 0.0;
    let mut max_ext = 0.0f64;
    let mut keys = Vec::with_capacity(shapes.len());
    let mut extents = Vec::with_capacity(shapes.len());
    for s in shapes {
        let (lo, hi) = bbox(s.pts.iter().copied());
        let ext = hi - lo;
        max_ext = max_ext.max(ext.max_element());
        area += s
            .tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| s.pts[i as usize]);
                0.5 * (b - a).perp_dot(c - a).abs()
            })
            .sum::<f64>();
        keys.push(ext.x * ext.y);
        extents.push(ext);
    }
    if max_ext <= 0.0 || p.xforms.is_empty() || p.max_tiles == 0 {
        return Ok(None);
    }
    let mut order: Vec<usize> = (0..shapes.len()).collect();
    let key = |index: usize| match p.order_mode {
        1 => extents[index].max_element(),
        2 => extents[index].x + extents[index].y,
        _ => keys[index],
    };
    order.sort_by(|&a, &b| key(b).total_cmp(&key(a)).then(a.cmp(&b)));
    let g = p.cells.max(1);
    let mut bases = BTreeMap::new();
    if !obstacles.is_empty() {
        let jobs: Vec<(usize, usize)> = obstacle_tiles(p, obstacles)
            .into_iter()
            .map(|t| (g, t))
            .collect();
        bases = jobs
            .par_iter()
            .map(|&(n, t)| {
                let (dim, cell) = dims(p.size, n);
                let origin = p.origin + p.tile_offset(t);
                ((n, t), obstacle_grid(dim, cell, origin, p.pad, obstacles))
            })
            .collect();
    }
    let setup = Setup {
        shapes,
        order,
        params: p,
        bases,
    };

    // Upper bounds: the largest island fits along the longest side, and the
    // total area fits in the allowed tiles.
    let side = p.size.max_element();
    let mut hi = (side / max_ext).min(p.max_scale);
    if area > 0.0 {
        let tile_area = if p.size.x == p.size.y {
            side
        } else {
            (p.size.x * p.size.y).sqrt()
        };
        let room = if p.max_tiles > 1 {
            tile_area * (p.max_tiles as f64).sqrt()
        } else {
            tile_area
        };
        hi = hi.min(room / area.sqrt());
    }

    // Fast path for capped scale (`rescale: false`, `texel_density`, `multi_tile`): try `hi` first.
    let mut batches = 0u64;
    if p.max_scale.is_finite() && hi == p.max_scale {
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        if let Some((placements, tiles_used)) = setup.attempt(hi, g) {
            progress.check()?;
            return Ok(Some(Packed {
                scale: hi,
                placements,
                tiles_used,
            }));
        }
    }

    // Uncapped adaptive bracket + binary search on target grid `g`
    // (with an optional 1024-cell warm start on large shape sets to narrow the
    // initial bracket without imposing any scale ceiling).
    let refine_iters = if p.effort.fine_step <= 0.006 {
        10usize
    } else if p.effort.fine_step <= 0.012 {
        8usize
    } else {
        6usize
    };
    let mut init_s = (hi * 0.65).min(hi);
    let mut init_up_step = 1.35f64;
    let mut init_down_step = 0.70f64;
    if g > 1024 && obstacles.is_empty() && shapes.len() >= 128 {
        let gw = 1024usize;
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        let ws = init_s;
        let warm_opt = if setup.attempt(ws, gw).is_some() {
            let mut wlo = ws;
            let mut whi = None;
            while wlo < hi * (1.0 - 1e-9) {
                let next = (wlo * 1.35).min(hi);
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if setup.attempt(next, gw).is_some() {
                    wlo = next;
                    if (next - hi).abs() <= hi * 1e-9 {
                        break;
                    }
                } else {
                    whi = Some(next);
                    break;
                }
            }
            if let Some(mut hf) = whi {
                for _ in 0..3 {
                    let mid = 0.5 * (wlo + hf);
                    progress.report("pack_raster_scale", batches, 0)?;
                    batches += 1;
                    if setup.attempt(mid, gw).is_some() {
                        wlo = mid;
                    } else {
                        hf = mid;
                    }
                }
            }
            Some(wlo)
        } else {
            let mut hf = ws;
            let mut cur = ws * 0.70;
            let mut found_w = None;
            while cur >= hi * 1e-6 {
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if setup.attempt(cur, gw).is_some() {
                    found_w = Some((cur, hf));
                    break;
                }
                hf = cur;
                cur *= 0.70;
            }
            if let Some((mut wlo, mut whi)) = found_w {
                for _ in 0..3 {
                    let mid = 0.5 * (wlo + whi);
                    progress.report("pack_raster_scale", batches, 0)?;
                    batches += 1;
                    if setup.attempt(mid, gw).is_some() {
                        wlo = mid;
                    } else {
                        whi = mid;
                    }
                }
                Some(wlo)
            } else {
                None
            }
        };
        if let Some(w_scale) = warm_opt {
            init_s = (w_scale * 1.02).min(hi);
            init_up_step = 1.04;
            init_down_step = 0.95;
        }
    }

    let s = init_s;
    progress.report("pack_raster_scale", batches, 0)?;
    batches += 1;
    let (mut lo, mut hi_fail, mut best) =
        if let Some((placements, tiles_used)) = setup.attempt(s, g) {
            let mut lo = s;
            let mut best = Packed {
                scale: s,
                placements,
                tiles_used,
            };
            let mut hi_fail = None;
            let mut step = init_up_step;
            while lo < hi * (1.0 - 1e-9) {
                let next = (lo * step).min(hi);
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if let Some((pl, tu)) = setup.attempt(next, g) {
                    lo = next;
                    best = Packed {
                        scale: next,
                        placements: pl,
                        tiles_used: tu,
                    };
                    if (next - hi).abs() <= hi * 1e-9 {
                        progress.check()?;
                        return Ok(Some(best));
                    }
                    step = (1.0 + (step - 1.0) * 2.0).min(1.50);
                } else {
                    hi_fail = Some(next);
                    break;
                }
            }
            let Some(hf) = hi_fail else {
                progress.check()?;
                return Ok(Some(best));
            };
            (lo, hf, best)
        } else {
            let mut hi_fail = s;
            let mut dstep = init_down_step;
            let mut cur = s * dstep;
            let found = loop {
                if cur < hi * 1e-6 {
                    progress.check()?;
                    return Ok(None);
                }
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if let Some((pl, tu)) = setup.attempt(cur, g) {
                    break Packed {
                        scale: cur,
                        placements: pl,
                        tiles_used: tu,
                    };
                }
                hi_fail = cur;
                dstep = (1.0 - (1.0 - dstep) * 2.0).max(0.70);
                cur *= dstep;
            };
            (found.scale, hi_fail, found)
        };

    for _ in 0..refine_iters {
        if hi_fail - lo <= lo * 0.002 {
            break;
        }
        let mid = 0.5 * (lo + hi_fail);
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        if let Some((pl, tu)) = setup.attempt(mid, g) {
            lo = mid;
            best = Packed {
                scale: mid,
                placements: pl,
                tiles_used: tu,
            };
        } else {
            hi_fail = mid;
        }
    }
    progress.check()?;
    Ok(Some(best))
}

/// Async raster packer for browser WebGPU. Expensive placement searches run
/// compute shaders when WebGPU is available; adapter or mapping failures fall
/// back to the same CPU search. Await this from the browser event loop.
pub async fn pack_with_progress_async(
    shapes: &[Shape],
    obstacles: &[[DVec2; 3]],
    p: &Params,
    progress: &Progress,
) -> Result<Option<Packed>, Cancelled> {
    progress.check()?;
    let mut area = 0.0;
    let mut max_ext = 0.0f64;
    let mut keys = Vec::with_capacity(shapes.len());
    let mut extents = Vec::with_capacity(shapes.len());
    for s in shapes {
        let (lo, hi) = bbox(s.pts.iter().copied());
        let ext = hi - lo;
        max_ext = max_ext.max(ext.max_element());
        area += s
            .tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| s.pts[i as usize]);
                0.5 * (b - a).perp_dot(c - a).abs()
            })
            .sum::<f64>();
        keys.push(ext.x * ext.y);
        extents.push(ext);
    }
    if max_ext <= 0.0 || p.xforms.is_empty() || p.max_tiles == 0 {
        return Ok(None);
    }
    let mut order: Vec<usize> = (0..shapes.len()).collect();
    let key = |index: usize| match p.order_mode {
        1 => extents[index].max_element(),
        2 => extents[index].x + extents[index].y,
        _ => keys[index],
    };
    order.sort_by(|&a, &b| key(b).total_cmp(&key(a)).then(a.cmp(&b)));
    let g = p.cells.max(1);
    let mut bases = BTreeMap::new();
    if !obstacles.is_empty() {
        let jobs: Vec<(usize, usize)> = obstacle_tiles(p, obstacles)
            .into_iter()
            .map(|t| (g, t))
            .collect();
        bases = jobs
            .par_iter()
            .map(|&(n, t)| {
                let (dim, cell) = dims(p.size, n);
                let origin = p.origin + p.tile_offset(t);
                ((n, t), obstacle_grid(dim, cell, origin, p.pad, obstacles))
            })
            .collect();
    }
    let setup = Setup {
        shapes,
        order,
        params: p,
        bases,
    };
    let side = p.size.max_element();
    let mut hi = (side / max_ext).min(p.max_scale);
    if area > 0.0 {
        let tile_area = if p.size.x == p.size.y {
            side
        } else {
            (p.size.x * p.size.y).sqrt()
        };
        let room = if p.max_tiles > 1 {
            tile_area * (p.max_tiles as f64).sqrt()
        } else {
            tile_area
        };
        hi = hi.min(room / area.sqrt());
    }
    let finder = if gpu::enabled() {
        gpu::Finder::new_async(false).await.ok()
    } else {
        None
    };
    let mut batches = 0u64;
    if p.max_scale.is_finite() && hi == p.max_scale {
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        if let Some((placements, tiles_used)) = setup.attempt_async(hi, g, finder.as_ref()).await {
            progress.check()?;
            return Ok(Some(Packed {
                scale: hi,
                placements,
                tiles_used,
            }));
        }
    }
    let refine_iters = if p.effort.fine_step <= 0.006 {
        10usize
    } else if p.effort.fine_step <= 0.012 {
        8usize
    } else {
        6usize
    };
    let mut init_s = (hi * 0.65).min(hi);
    let mut init_up_step = 1.35f64;
    let mut init_down_step = 0.70f64;
    if g > 1024 && obstacles.is_empty() && shapes.len() >= 128 {
        let gw = 1024usize;
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        let ws = init_s;
        let warm_opt = if setup.attempt_async(ws, gw, finder.as_ref()).await.is_some() {
            let mut wlo = ws;
            let mut whi = None;
            while wlo < hi * (1.0 - 1e-9) {
                let next = (wlo * 1.35).min(hi);
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if setup
                    .attempt_async(next, gw, finder.as_ref())
                    .await
                    .is_some()
                {
                    wlo = next;
                    if (next - hi).abs() <= hi * 1e-9 {
                        break;
                    }
                } else {
                    whi = Some(next);
                    break;
                }
            }
            if let Some(mut hf) = whi {
                for _ in 0..3 {
                    let mid = 0.5 * (wlo + hf);
                    progress.report("pack_raster_scale", batches, 0)?;
                    batches += 1;
                    if setup
                        .attempt_async(mid, gw, finder.as_ref())
                        .await
                        .is_some()
                    {
                        wlo = mid;
                    } else {
                        hf = mid;
                    }
                }
            }
            Some(wlo)
        } else {
            let mut hf = ws;
            let mut cur = ws * 0.70;
            let mut found_w = None;
            while cur >= hi * 1e-6 {
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if setup
                    .attempt_async(cur, gw, finder.as_ref())
                    .await
                    .is_some()
                {
                    found_w = Some((cur, hf));
                    break;
                }
                hf = cur;
                cur *= 0.70;
            }
            if let Some((mut wlo, mut whi)) = found_w {
                for _ in 0..3 {
                    let mid = 0.5 * (wlo + whi);
                    progress.report("pack_raster_scale", batches, 0)?;
                    batches += 1;
                    if setup
                        .attempt_async(mid, gw, finder.as_ref())
                        .await
                        .is_some()
                    {
                        wlo = mid;
                    } else {
                        whi = mid;
                    }
                }
                Some(wlo)
            } else {
                None
            }
        };
        if let Some(w_scale) = warm_opt {
            init_s = (w_scale * 1.02).min(hi);
            init_up_step = 1.04;
            init_down_step = 0.95;
        }
    }

    let s = init_s;
    progress.report("pack_raster_scale", batches, 0)?;
    batches += 1;
    let (mut lo, mut hi_fail, mut best) =
        if let Some((placements, tiles_used)) = setup.attempt_async(s, g, finder.as_ref()).await {
            let mut lo = s;
            let mut best = Packed {
                scale: s,
                placements,
                tiles_used,
            };
            let mut hi_fail = None;
            let mut step = init_up_step;
            while lo < hi * (1.0 - 1e-9) {
                let next = (lo * step).min(hi);
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if let Some((pl, tu)) = setup.attempt_async(next, g, finder.as_ref()).await {
                    lo = next;
                    best = Packed {
                        scale: next,
                        placements: pl,
                        tiles_used: tu,
                    };
                    if (next - hi).abs() <= hi * 1e-9 {
                        progress.check()?;
                        return Ok(Some(best));
                    }
                    step = (1.0 + (step - 1.0) * 2.0).min(1.50);
                } else {
                    hi_fail = Some(next);
                    break;
                }
            }
            let Some(hf) = hi_fail else {
                progress.check()?;
                return Ok(Some(best));
            };
            (lo, hf, best)
        } else {
            let mut hi_fail = s;
            let mut dstep = init_down_step;
            let mut cur = s * dstep;
            let found = loop {
                if cur < hi * 1e-6 {
                    progress.check()?;
                    return Ok(None);
                }
                progress.report("pack_raster_scale", batches, 0)?;
                batches += 1;
                if let Some((pl, tu)) = setup.attempt_async(cur, g, finder.as_ref()).await {
                    break Packed {
                        scale: cur,
                        placements: pl,
                        tiles_used: tu,
                    };
                }
                hi_fail = cur;
                dstep = (1.0 - (1.0 - dstep) * 2.0).max(0.70);
                cur *= dstep;
            };
            (found.scale, hi_fail, found)
        };

    for _ in 0..refine_iters {
        if hi_fail - lo <= lo * 0.002 {
            break;
        }
        let mid = 0.5 * (lo + hi_fail);
        progress.report("pack_raster_scale", batches, 0)?;
        batches += 1;
        if let Some((pl, tu)) = setup.attempt_async(mid, g, finder.as_ref()).await {
            lo = mid;
            best = Packed {
                scale: mid,
                placements: pl,
                tiles_used: tu,
            };
        } else {
            hi_fail = mid;
        }
    }
    progress.check()?;
    Ok(Some(best))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xform_mirror_and_angle() {
        let p = DVec2::new(1.0, 2.0);
        assert_eq!(Xform::IDENTITY.apply(p), p);
        assert_eq!(Xform::quarter(1).apply(p), DVec2::new(-2.0, 1.0));
        let m = Xform {
            mirror: true,
            ..Xform::IDENTITY
        };
        assert_eq!(m.apply(p), DVec2::new(-1.0, 2.0));
        let a = Xform {
            angle: std::f64::consts::FRAC_PI_2,
            ..Xform::IDENTITY
        };
        assert!((a.apply(p) - DVec2::new(-2.0, 1.0)).length() < 1e-12);
    }

    #[test]
    fn rectangular_grid_dims() {
        let ((gx, gy), cell) = dims(DVec2::new(2.0, 1.0), 100);
        assert_eq!((gx, gy), (100, 50));
        assert!((cell - 0.02).abs() < 1e-15);
        assert_eq!(dims(DVec2::splat(0.5), 64).0, (64, 64));
    }

    #[test]
    fn async_pack_matches_sync_pack() {
        let shapes = [Shape {
            pts: vec![DVec2::ZERO, DVec2::X * 0.3, DVec2::Y * 0.3],
            tris: vec![[0, 1, 2]],
        }];
        let p = Params {
            origin: DVec2::ZERO,
            size: DVec2::ONE,
            pad: 0.01,
            cells: 64,
            xforms: vec![Xform::IDENTITY],
            max_scale: 1.0,
            max_tiles: 1,
            cols: 1,
            effort: Effort {
                coarse_trials: 2,
                coarse_ratio: 0.9,
                refine_trials: 2,
                fine_range: (-1, 1),
                fine_step: 0.01,
            },
            order_mode: 0,
        };
        let sync = pack(&shapes, &[], &p).unwrap();
        let asynchronous = pollster::block_on(pack_with_progress_async(
            &shapes,
            &[],
            &p,
            &Progress::default(),
        ))
        .unwrap()
        .unwrap();
        assert_eq!(asynchronous.scale, sync.scale);
        assert_eq!(asynchronous.tiles_used, sync.tiles_used);
        assert_eq!(asynchronous.placements[0].offset, sync.placements[0].offset);
    }

    #[test]
    fn disk_kernel_enforces_exact_euclidean_clearance() {
        let cell = 1.0 / 2048.0;
        let pad = 4.0 * cell;
        let kernel = DiskKernel::new(pad, cell);
        // Any cell offset `(dx, dy)` NOT blocked by `kernel` must have minimum
        // Euclidean gap `>= 4.0 - 1e-6` cells between unit squares `[0,1]^2`
        // and `[dx, dx+1] x [dy, dy+1]`.
        for dy in 0..=(kernel.rad + 2) {
            let blocked_rx = kernel.row_rx.get(dy).copied().flatten();
            for dx in 0..=(kernel.rad + 2) {
                let is_blocked = blocked_rx.is_some_and(|rx| dx <= rx);
                if !is_blocked {
                    let gx = (dx.saturating_sub(1)) as f64;
                    let gy = (dy.saturating_sub(1)) as f64;
                    let euclid_cells = (gx * gx + gy * gy).sqrt();
                    assert!(
                        euclid_cells >= 4.0 - 1e-5,
                        "unblocked cell offset ({dx}, {dy}) had Euclidean gap {euclid_cells} < 4"
                    );
                }
            }
        }
        // Corner cell `(4, 4)` has min square-to-square gap `sqrt(3^2 + 3^2) = 4.2426 >= 4.0`,
        // so circular disk dilation trims it whereas Chebyshev square dilation blocked it.
        assert!(
            kernel.row_rx.get(4).copied().flatten().unwrap_or(0) < 4,
            "disk dilation should trim diagonal corner over-padding at (4, 4)"
        );
    }

    #[test]
    fn many_fragment_pack_avoids_coarse_quantization_loss() {
        // 600 small procedural quads of varying aspect ratios with 4px padding on a 2048px tile.
        let mut shapes = Vec::with_capacity(600);
        let mut state = 0x1234_5678_9abc_def0u64;
        let mut total_raw_area = 0.0;
        for _ in 0..600 {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let w = 0.004 + ((state >> 32) as f64 / u32::MAX as f64) * 0.018;
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let h = 0.004 + ((state >> 32) as f64 / u32::MAX as f64) * 0.018;
            total_raw_area += w * h;
            shapes.push(Shape {
                pts: vec![
                    DVec2::ZERO,
                    DVec2::new(w, 0.0),
                    DVec2::new(w, h),
                    DVec2::new(0.0, h),
                ],
                tris: vec![[0, 1, 2], [0, 2, 3]],
            });
        }
        let margin = 4.0 / 2048.0;
        let p = Params {
            origin: DVec2::splat(margin),
            size: DVec2::splat(1.0 - 2.0 * margin),
            pad: 4.0 / 2048.0,
            cells: 2040,
            xforms: vec![
                Xform::quarter(0),
                Xform::quarter(1),
                Xform::quarter(2),
                Xform::quarter(3),
            ],
            max_scale: f64::INFINITY,
            max_tiles: 1,
            cols: 1,
            effort: Effort::NORMAL,
            order_mode: 0,
        };
        let packed = pack(&shapes, &[], &p).expect("600 fragments must pack");
        let coverage = total_raw_area * packed.scale * packed.scale;
        assert!(
            coverage > 0.50,
            "expected > 50% UV coverage on 600 fragments with 4px padding, got {:.2}%",
            coverage * 100.0
        );
    }
}
