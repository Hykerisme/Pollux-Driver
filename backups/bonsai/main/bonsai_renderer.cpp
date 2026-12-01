#include "bonsai_renderer.hpp"

#include "bonsai_math.h"
#include "bonsai_scene_data.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

namespace
{

// ---- integer scanline fill tuning -------------------------------------
constexpr int kSubrows = 4;                        // vertical samples per pixel row
constexpr int kHorizUnits = 64;                    // horizontal units per fully covered pixel
constexpr int kUnitsFull = kSubrows * kHorizUnits; // 256
constexpr int kMaxActive = 16;
constexpr int kMaxVertices = 48;
constexpr int kEllipseVerts = 16;
constexpr int32_t kSubOffsets[kSubrows] = {
    (1 << 16) / 8,
    3 * (1 << 16) / 8,
    5 * (1 << 16) / 8,
    7 * (1 << 16) / 8,
};

inline uint16_t pack_rgb565(uint32_t r, uint32_t g, uint32_t b)
{
    return static_cast<uint16_t>(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) | (b >> 3));
}

inline void unpack_rgb565(uint16_t c, uint32_t &r, uint32_t &g, uint32_t &b)
{
    const uint32_t r5 = (c >> 11) & 0x1Fu;
    const uint32_t g6 = (c >> 5) & 0x3Fu;
    const uint32_t b5 = c & 0x1Fu;
    r = (r5 << 3) | (r5 >> 2);
    g = (g6 << 2) | (g6 >> 4);
    b = (b5 << 3) | (b5 >> 2);
}

// Exact floor(v / 255) for 0 <= v <= 65535 (integer alpha blending).
inline uint32_t div255(uint32_t v)
{
    return (v * 0x8081u) >> 23;
}

inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

inline int32_t to_q16(float v)
{
    v = clampf(v, -30000.0f, 30000.0f);
    return static_cast<int32_t>(lrintf(v * 65536.0f));
}

void *alloc_buffer(size_t bytes, bool prefer_psram)
{
#ifdef ESP_PLATFORM
    if (prefer_psram)
    {
        void *p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (p != nullptr)
            return p;
    }
    return heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#else
    (void)prefer_psram;
    return std::malloc(bytes);
#endif
}

void free_buffer(void *p)
{
#ifdef ESP_PLATFORM
    heap_caps_free(p);
#else
    std::free(p);
#endif
}

// Full-coverage span fill: opaque spans become plain 16-bit stores, the
// translucent case blends in RGB565 space (no 8-8-8 unpack/repack).
inline void fill_span(uint16_t *row, int x0, int x1, uint32_t sr5, uint32_t sg6, uint32_t sb5, uint32_t a)
{
    if (x1 < x0)
        return;
    if (a >= 255)
    {
        const uint16_t c = static_cast<uint16_t>((sr5 << 11) | (sg6 << 5) | sb5);
        for (int x = x0; x <= x1; ++x)
        {
            row[x] = c;
        }
        return;
    }
    const uint32_t inv = 255 - a;
    for (int x = x0; x <= x1; ++x)
    {
        const uint16_t d = row[x];
        const uint32_t dr = (d >> 11) & 0x1Fu;
        const uint32_t dg = (d >> 5) & 0x3Fu;
        const uint32_t db = d & 0x1Fu;
        const uint32_t nr = div255(sr5 * a + dr * inv);
        const uint32_t ng = div255(sg6 * a + dg * inv);
        const uint32_t nb = div255(sb5 * a + db * inv);
        row[x] = static_cast<uint16_t>((nr << 11) | (ng << 5) | nb);
    }
}

// Partial-coverage edge span: alpha comes from the 1/64 px coverage units.
inline void blend_edge_span(uint16_t *row, int x0, int x1, const uint16_t *cov, uint32_t sr5, uint32_t sg6,
                            uint32_t sb5, uint32_t a)
{
    for (int x = x0; x <= x1; ++x)
    {
        const uint32_t units = cov[x];
        if (units == 0)
            continue;
        uint32_t alpha = (a * units) >> 8;
        if (alpha == 0)
            continue;
        if (alpha >= 255)
        {
            row[x] = static_cast<uint16_t>((sr5 << 11) | (sg6 << 5) | sb5);
            continue;
        }
        const uint32_t inv = 255 - alpha;
        const uint16_t d = row[x];
        const uint32_t dr = (d >> 11) & 0x1Fu;
        const uint32_t dg = (d >> 5) & 0x3Fu;
        const uint32_t db = d & 0x1Fu;
        const uint32_t nr = div255(sr5 * alpha + dr * inv);
        const uint32_t ng = div255(sg6 * alpha + dg * inv);
        const uint32_t nb = div255(sb5 * alpha + db * inv);
        row[x] = static_cast<uint16_t>((nr << 11) | (ng << 5) | nb);
    }
}

bool shape_is_span_path(const BsDrawShape &s)
{
    if (s.a == 0)
        return false;
    switch (s.type)
    {
    case BS_SHAPE_ELLIPSE:
        return s.filled != 0;
    case BS_SHAPE_RECT:
        return s.filled != 0 && s.extra < 0.5f;
    case BS_SHAPE_TRIANGLE:
        return s.filled != 0;
    case BS_SHAPE_TRAPEZOID:
        return s.filled != 0;
    default:
        return false;
    }
}

} // namespace

BsRenderer::~BsRenderer()
{
    if (spans_ != nullptr)
    {
        free_buffer(spans_);
        spans_ = nullptr;
    }
    if (cov_row_ != nullptr)
    {
        free_buffer(cov_row_);
        cov_row_ = nullptr;
    }
    if (edges_ != nullptr)
    {
        free_buffer(edges_);
        edges_ = nullptr;
    }
}

bool BsRenderer::init(int div)
{
    if (div < 1)
        div = 1;
    if (div > 2)
        div = 2; // 466 = 2 * 233; only integer scale factors
    div_ = div;
    size_ = BONSAI_CANVAS_WIDTH / div;
    scale_ = 1.0f / static_cast<float>(div);

    spans_ = static_cast<int16_t *>(alloc_buffer(static_cast<size_t>(size_) * 2 * sizeof(int16_t), false));
    cov_row_ = static_cast<uint16_t *>(alloc_buffer(static_cast<size_t>(size_) * sizeof(uint16_t), false));
    if (spans_ == nullptr || cov_row_ == nullptr)
    {
        return false;
    }

    const float cx = (static_cast<float>(size_) - 1.0f) * 0.5f;
    const float cy = cx;
    const float radius = static_cast<float>(size_) * 0.5f - 0.5f;
    for (int y = 0; y < size_; ++y)
    {
        int x_min = size_;
        int x_max = -1;
        for (int x = 0; x < size_; ++x)
        {
            const float dx = static_cast<float>(x) - cx;
            const float dy = static_cast<float>(y) - cy;
            if (sqrtf(dx * dx + dy * dy) < radius + 0.5f)
            {
                if (x < x_min)
                    x_min = x;
                if (x > x_max)
                    x_max = x;
            }
        }
        spans_[y * 2 + 0] = static_cast<int16_t>(x_min);
        spans_[y * 2 + 1] = static_cast<int16_t>(x_max);
    }
    return true;
}

bool BsRenderer::ensure_edge_capacity(int32_t needed)
{
    if (needed <= edge_capacity_)
        return true;
    SpanEdge *pool = static_cast<SpanEdge *>(alloc_buffer(static_cast<size_t>(needed) * sizeof(SpanEdge), true));
    if (pool == nullptr)
        return false;
    if (edges_ != nullptr)
        free_buffer(edges_);
    edges_ = pool;
    edge_capacity_ = needed;
    return true;
}

void BsRenderer::begin_frame(const BsDrawShape *shapes, int count, uint8_t bg_r, uint8_t bg_g, uint8_t bg_b)
{
    shapes_ = shapes;
    shape_count_ = count < kMaxShapes ? count : kMaxShapes;
    bg_r_ = bg_r;
    bg_g_ = bg_g;
    bg_b_ = bg_b;
    bg565_ = pack_rgb565(bg_r, bg_g, bg_b);
    drawn_px_ = 0;
    build_geometry();
}

int BsRenderer::build_polygon_edges(const float *xs, const float *ys, int count, int first_edge)
{
    if (count < 3 || count > kMaxVertices)
        return 0;
    int32_t qx[kMaxVertices];
    int32_t qy[kMaxVertices];
    for (int i = 0; i < count; ++i)
    {
        qx[i] = to_q16(xs[i]);
        qy[i] = to_q16(ys[i]);
    }

    int edge_count = 0;
    SpanEdge *pool = edges_ + first_edge;
    for (int i = 0; i < count; ++i)
    {
        const int j = (i + 1) % count;
        int32_t xa = qx[i], ya = qy[i];
        int32_t xb = qx[j], yb = qy[j];
        if (ya == yb)
            continue; // horizontal edges do not bound spans
        if (ya > yb)
        {
            const int32_t tx = xa;
            xa = xb;
            xb = tx;
            const int32_t ty = ya;
            ya = yb;
            yb = ty;
        }
        SpanEdge &e = pool[edge_count++];
        e.ymin = ya;
        e.ymax = yb;
        e.x0 = xa;
        int64_t slope = (static_cast<int64_t>(xb - xa) << 16) / (yb - ya);
        if (slope > INT32_MAX)
            slope = INT32_MAX;
        if (slope < INT32_MIN)
            slope = INT32_MIN;
        e.slope = static_cast<int32_t>(slope);
    }

    // Insertion sort by ymin; per shape there are at most 96 edges.
    for (int i = 1; i < edge_count; ++i)
    {
        const SpanEdge tmp = pool[i];
        int j = i - 1;
        while (j >= 0 && pool[j].ymin > tmp.ymin)
        {
            pool[j + 1] = pool[j];
            --j;
        }
        pool[j + 1] = tmp;
    }
    return edge_count;
}

void BsRenderer::build_geometry()
{
    int32_t needed = 0;
    for (int i = 0; i < shape_count_; ++i)
    {
        const BsDrawShape &s = shapes_[i];
        if (!shape_is_span_path(s))
            continue;
        if (s.type == BS_SHAPE_ELLIPSE)
            needed += kEllipseVerts;
        else if (s.type == BS_SHAPE_RECT)
            needed += 4;
        else if (s.type == BS_SHAPE_TRAPEZOID)
            needed += 4;
        else
            needed += 3;
    }
    if (!ensure_edge_capacity(needed))
    {
        shape_count_ = 0;
        return;
    }

    int32_t first_edge = 0;
    for (int i = 0; i < shape_count_; ++i)
    {
        const BsDrawShape &s = shapes_[i];
        ShapeGeom &g = geoms_[i];
        g.first_edge = first_edge;
        g.edge_count = 0;
        g.row_y0 = 0;
        g.row_y1 = -1;
        g.has_spans = 0;

        if (!shape_is_span_path(s))
            continue;

        const float cx = s.cx * scale_;
        const float cy = s.cy * scale_;
        const float ca = bs::cos_d(s.rot);
        const float sa = bs::sin_d(s.rot);

        float xs[kEllipseVerts];
        float ys[kEllipseVerts];
        int vert_count = 0;

        if (s.type == BS_SHAPE_ELLIPSE)
        {
            const float rx = fabsf(s.w) * 0.5f * scale_;
            const float ry = fabsf(s.h) * 0.5f * scale_;
            if (rx < 0.25f || ry < 0.25f)
                continue;
            for (int k = 0; k < kEllipseVerts; ++k)
            {
                const float t = (360.0f * static_cast<float>(k)) / static_cast<float>(kEllipseVerts);
                const float ux = bs::cos_d(t) * rx;
                const float uy = bs::sin_d(t) * ry;
                xs[k] = cx + ux * ca - uy * sa;
                ys[k] = cy + ux * sa + uy * ca;
            }
            vert_count = kEllipseVerts;
        }
        else if (s.type == BS_SHAPE_RECT)
        {
            const float hw = fabsf(s.w) * 0.5f * scale_;
            const float hh = fabsf(s.h) * 0.5f * scale_;
            if (hw < 0.5f || hh < 0.5f)
                continue;
            const float lx[4] = {-hw, hw, hw, -hw};
            const float ly[4] = {-hh, -hh, hh, hh};
            for (int k = 0; k < 4; ++k)
            {
                xs[k] = cx + lx[k] * ca - ly[k] * sa;
                ys[k] = cy + lx[k] * sa + ly[k] * ca;
            }
            vert_count = 4;
        }
        else if (s.type == BS_SHAPE_TRIANGLE)
        {
            const float hw = fmaxf(1.0f, fabsf(s.w) * 0.5f * scale_);
            const float hh = fmaxf(1.0f, fabsf(s.h) * 0.5f * scale_);
            const float lx[3] = {0.0f, hw, -hw};
            const float ly[3] = {-hh, hh, hh};
            for (int k = 0; k < 3; ++k)
            {
                xs[k] = cx + lx[k] * ca - ly[k] * sa;
                ys[k] = cy + lx[k] * sa + ly[k] * ca;
            }
            vert_count = 3;
        }
        else
        { // trapezoid
            const float hbw = fmaxf(0.5f, fabsf(s.w) * 0.5f * scale_);
            const float htw = fmaxf(0.5f, fabsf(s.extra) * 0.5f * scale_);
            const float hh = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
            const float lx[4] = {-htw, htw, hbw, -hbw};
            const float ly[4] = {-hh, -hh, hh, hh};
            for (int k = 0; k < 4; ++k)
            {
                xs[k] = cx + lx[k] * ca - ly[k] * sa;
                ys[k] = cy + lx[k] * sa + ly[k] * ca;
            }
            vert_count = 4;
        }

        const int ec = build_polygon_edges(xs, ys, vert_count, first_edge);
        if (ec < 2)
            continue;

        int32_t y_min = INT32_MAX;
        int32_t y_max = INT32_MIN;
        for (int k = 0; k < ec; ++k)
        {
            const SpanEdge &e = edges_[first_edge + k];
            if (e.ymin < y_min)
                y_min = e.ymin;
            if (e.ymax > y_max)
                y_max = e.ymax;
        }
        g.first_edge = first_edge;
        g.edge_count = ec;
        g.row_y0 = y_min >> 16;            // floor
        g.row_y1 = (y_max + 0xFFFF) >> 16; // ceil - 1 (last touched row)
        if (g.row_y0 < 0)
            g.row_y0 = 0;
        if (g.row_y1 >= size_)
            g.row_y1 = size_ - 1;
        g.has_spans = (g.row_y0 <= g.row_y1) ? 1 : 0;
        first_edge += ec;
    }
}

void BsRenderer::draw_rows(uint16_t *dst, int row0, int row1)
{
    dst_ = dst;
    band_y0_ = row0;
    band_y1_ = row1;
    if (row1 > size_)
        row1 = size_;
    for (int y = row0; y < row1; ++y)
    {
        uint16_t *row = dst + static_cast<size_t>(y - row0) * size_;
        for (int x = 0; x < size_; ++x)
        {
            row[x] = bg565_;
        }
    }
    for (int i = 0; i < shape_count_; ++i)
    {
        draw_shape_band(i);
    }
}

void BsRenderer::draw_shape_band(int index)
{
    const BsDrawShape &s = shapes_[index];
    if (s.a == 0)
        return;
    const ShapeGeom &g = geoms_[index];
    if (g.has_spans && g.edge_count >= 2)
    {
        rasterize_edges(g, s.r, s.g, s.b, s.a);
        return;
    }
    switch (s.type)
    {
    case BS_SHAPE_ELLIPSE:
        draw_ellipse_outline_sdf(s);
        break;
    case BS_SHAPE_RECT:
        draw_rect_sdf(s);
        break;
    case BS_SHAPE_LINE:
        draw_line_sdf(s);
        break;
    case BS_SHAPE_TRIANGLE:
        draw_triangle_sdf(s);
        break;
    case BS_SHAPE_TRAPEZOID:
        draw_trapezoid_sdf(s);
        break;
    case BS_SHAPE_ARC:
        draw_arc_sdf(s);
        break;
    default:
        break;
    }
}

void BsRenderer::blend_pixel(int x, int y, uint32_t sr, uint32_t sg, uint32_t sb, uint32_t sa)
{
    if (y < band_y0_ || y >= band_y1_ || sa == 0)
        return;
    const int x0 = spans_[y * 2 + 0];
    const int x1 = spans_[y * 2 + 1];
    if (x < x0 || x > x1)
        return;

    uint16_t &dst = dst_[static_cast<size_t>(y - band_y0_) * size_ + x];
    ++drawn_px_;
    if (sa >= 255)
    {
        dst = pack_rgb565(sr, sg, sb);
        return;
    }

    uint32_t dr, dg, db;
    unpack_rgb565(dst, dr, dg, db);
    const uint32_t inv = 255u - sa;
    dst = pack_rgb565(div255(sr * sa + dr * inv), div255(sg * sa + dg * inv), div255(sb * sa + db * inv));
}

// ---------------------------------------------------------------------------
// Integer scanline rasterizer
// ---------------------------------------------------------------------------

void BsRenderer::rasterize_edges(const ShapeGeom &geom, uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    const SpanEdge *edges = edges_ + geom.first_edge;
    const int edge_count = geom.edge_count;

    int y_start = geom.row_y0;
    int y_end = geom.row_y1;
    if (y_start < band_y0_)
        y_start = band_y0_;
    if (y_end > band_y1_ - 1)
        y_end = band_y1_ - 1;
    if (y_start > y_end)
        return;

    const uint32_t sr5 = r >> 3;
    const uint32_t sg6 = g >> 2;
    const uint32_t sb5 = b >> 3;

    int32_t active[kMaxActive];
    int active_count = 0;
    int add_idx = 0;

    for (int y = y_start; y <= y_end; ++y)
    {
        const int clip0 = spans_[y * 2 + 0];
        const int clip1 = spans_[y * 2 + 1];
        if (clip1 < clip0)
            continue;

        uint16_t *dst_row = dst_ + static_cast<size_t>(y - band_y0_) * size_;
        const int32_t cx0 = clip0 << 16;
        const int32_t cx1 = (clip1 + 1) << 16;
        memset(cov_row_ + clip0, 0, static_cast<size_t>(clip1 - clip0 + 1) * sizeof(uint16_t));

        int32_t sub_l[kSubrows];
        int32_t sub_r[kSubrows];
        int valid_subs = 0;
        int32_t full_l = INT32_MIN;
        int32_t full_r = INT32_MAX;

        for (int s = 0; s < kSubrows; ++s)
        {
            const int32_t ys = (y << 16) + kSubOffsets[s];
            while (add_idx < edge_count && edges[add_idx].ymin <= ys)
            {
                // Edges above the current band are already dead; skip them
                // so they cannot crowd out the edges that cross this row.
                if (edges[add_idx].ymax > ys && active_count < kMaxActive)
                {
                    active[active_count++] = add_idx;
                }
                ++add_idx;
            }
            int w = 0;
            for (int k = 0; k < active_count; ++k)
            {
                if (edges[active[k]].ymax > ys)
                {
                    active[w++] = active[k];
                }
            }
            active_count = w;

            int32_t lo = INT32_MAX;
            int32_t hi = INT32_MIN;
            for (int k = 0; k < active_count; ++k)
            {
                const SpanEdge &e = edges[active[k]];
                const int32_t x = e.x0 + static_cast<int32_t>((static_cast<int64_t>(ys - e.ymin) * e.slope) >> 16);
                if (x < lo)
                    lo = x;
                if (x > hi)
                    hi = x;
            }
            if (hi <= lo)
                continue;
            if (lo < cx0)
                lo = cx0;
            if (hi > cx1)
                hi = cx1;
            if (hi <= lo)
                continue;

            sub_l[valid_subs] = lo;
            sub_r[valid_subs] = hi;
            ++valid_subs;
            if (lo > full_l)
                full_l = lo;
            if (hi < full_r)
                full_r = hi;
        }
        if (valid_subs == 0)
            continue;

        int edge_l = INT_MAX;
        int edge_r = INT_MIN;
        for (int k = 0; k < valid_subs; ++k)
        {
            const int l = sub_l[k] >> 16;
            const int rr = (sub_r[k] - 1) >> 16;
            if (l < edge_l)
                edge_l = l;
            if (rr > edge_r)
                edge_r = rr;
        }
        if (edge_l < clip0)
            edge_l = clip0;
        if (edge_r > clip1)
            edge_r = clip1;
        if (edge_l > edge_r)
            continue;

        // Pixels covered by every sub-scanline are filled directly; only the
        // edge columns go through the coverage buffer. This halves the passes
        // over the interior of the large layers.
        int full_px_l = size_;
        int full_px_r = -1;
        bool has_full = false;
        if (valid_subs == kSubrows && full_r > full_l)
        {
            full_px_l = (full_l + 0xFFFF) >> 16;
            full_px_r = (full_r >> 16) - 1;
            if (full_px_l <= full_px_r)
            {
                const int a0 = full_px_l > clip0 ? full_px_l : clip0;
                const int a1 = full_px_r < clip1 ? full_px_r : clip1;
                if (a0 <= a1)
                {
                    has_full = true;
                    fill_span(dst_row, a0, a1, sr5, sg6, sb5, a);
                    drawn_px_ += a1 - a0 + 1;
                }
            }
        }

        for (int k = 0; k < valid_subs; ++k)
        {
            const int32_t lo = sub_l[k];
            const int32_t hi = sub_r[k];
            const int iL = lo >> 16;
            const int iR = (hi - 1) >> 16;

            int l_end = has_full ? (full_px_l - 1) : iR;
            if (l_end > iR)
                l_end = iR;
            for (int px = iL; px <= l_end; ++px)
            {
                const int32_t pl = px << 16;
                const int32_t pr = (px + 1) << 16;
                const int32_t ov = (hi < pr ? hi : pr) - (lo > pl ? lo : pl);
                if (ov > 0)
                {
                    cov_row_[px] = static_cast<uint16_t>(cov_row_[px] + ((ov * kHorizUnits + 32768) >> 16));
                }
            }

            if (has_full)
            {
                int r_start = full_px_r + 1;
                if (r_start < iL)
                    r_start = iL;
                for (int px = r_start; px <= iR; ++px)
                {
                    const int32_t pl = px << 16;
                    const int32_t pr = (px + 1) << 16;
                    const int32_t ov = (hi < pr ? hi : pr) - (lo > pl ? lo : pl);
                    if (ov > 0)
                    {
                        cov_row_[px] = static_cast<uint16_t>(cov_row_[px] + ((ov * kHorizUnits + 32768) >> 16));
                    }
                }
            }
        }

        auto blend_edge_range = [&](int x0, int x1) {
            blend_edge_span(dst_row, x0, x1, cov_row_, sr5, sg6, sb5, a);
            drawn_px_ += x1 - x0 + 1;
        };

        if (has_full)
        {
            const int left_end = full_px_l - 1;
            if (edge_l <= left_end)
            {
                blend_edge_range(edge_l, left_end < clip1 ? left_end : clip1);
            }
            const int right_start = full_px_r + 1;
            if (right_start <= edge_r)
            {
                blend_edge_range(right_start > clip0 ? right_start : clip0, edge_r);
            }
        }
        else
        {
            blend_edge_range(edge_l, edge_r);
        }
    }
}

// ---------------------------------------------------------------------------
// SDF fallback (small shapes: rounded rects, outline ellipse, line, arc)
// ---------------------------------------------------------------------------

namespace
{

inline float sd_rounded_box(float px, float py, float bx, float by, float r)
{
    const float qx = fabsf(px) - bx + r;
    const float qy = fabsf(py) - by + r;
    const float ox = qx > 0.0f ? qx : 0.0f;
    const float oy = qy > 0.0f ? qy : 0.0f;
    const float mn = qx > qy ? qx : qy;
    return sqrtf(ox * ox + oy * oy) + (mn < 0.0f ? mn : 0.0f) - r;
}

inline float sd_segment(float px, float py, float ax, float ay, float bx, float by)
{
    const float pax = px - ax, pay = py - ay;
    const float bax = bx - ax, bay = by - ay;
    const float denom = bax * bax + bay * bay;
    const float h = (denom > 1e-6f) ? clampf((pax * bax + pay * bay) * bs::rcp(denom), 0.0f, 1.0f) : 0.0f;
    const float dx = pax - bax * h;
    const float dy = pay - bay * h;
    return sqrtf(dx * dx + dy * dy);
}

inline float sd_triangle(float px, float py, float p0x, float p0y, float p1x, float p1y, float p2x, float p2y)
{
    const float e0x = p1x - p0x, e0y = p1y - p0y;
    const float e1x = p2x - p1x, e1y = p2y - p1y;
    const float e2x = p0x - p2x, e2y = p0y - p2y;

    const float v0x = px - p0x, v0y = py - p0y;
    const float v1x = px - p1x, v1y = py - p1y;
    const float v2x = px - p2x, v2y = py - p2y;

    auto dot2 = [](float x, float y) { return x * x + y * y; };
    auto proj = [&](float vx, float vy, float ex, float ey) {
        const float denom = dot2(ex, ey) > 1e-6f ? dot2(ex, ey) : 1e-6f;
        const float t = clampf((vx * ex + vy * ey) * bs::rcp(denom), 0.0f, 1.0f);
        const float dx = vx - ex * t;
        const float dy = vy - ey * t;
        return dot2(dx, dy);
    };

    const float d0 = proj(v0x, v0y, e0x, e0y);
    const float d1 = proj(v1x, v1y, e1x, e1y);
    const float d2 = proj(v2x, v2y, e2x, e2y);
    float d2min = d0 < d1 ? d0 : d1;
    if (d2 < d2min)
        d2min = d2;

    const float s = (e0x * e2y - e0y * e2x >= 0.0f) ? 1.0f : -1.0f;
    const float c0 = s * (v0x * e0y - v0y * e0x);
    const float c1 = s * (v1x * e1y - v1y * e1x);
    const float c2 = s * (v2x * e2y - v2y * e2x);
    const float inside = (c0 > 0.0f && c1 > 0.0f && c2 > 0.0f) ? -1.0f : 1.0f;
    return inside * sqrtf(d2min);
}

inline float sd_quad(float px, float py, const float qx[4], const float qy[4])
{
    auto dot2 = [](float x, float y) { return x * x + y * y; };
    float min_d2 = 1e18f;
    bool all_pos = true;
    bool all_neg = true;
    for (int i = 0; i < 4; ++i)
    {
        const int j = (i + 1) & 3;
        const float ex = qx[j] - qx[i], ey = qy[j] - qy[i];
        const float vx = px - qx[i], vy = py - qy[i];
        const float denom = dot2(ex, ey) > 1e-6f ? dot2(ex, ey) : 1e-6f;
        const float t = clampf((vx * ex + vy * ey) * bs::rcp(denom), 0.0f, 1.0f);
        const float dx = vx - ex * t;
        const float dy = vy - ey * t;
        const float dd = dot2(dx, dy);
        if (dd < min_d2)
            min_d2 = dd;

        const float cross = ex * vy - ey * vx;
        if (cross < 0.0f)
            all_pos = false;
        if (cross > 0.0f)
            all_neg = false;
    }
    const float sign = (all_pos || all_neg) ? -1.0f : 1.0f;
    return sign * sqrtf(min_d2);
}

} // namespace

// Compute clamped row bounds into y0/y1 for a bbox. Returns false if empty.
static bool clamp_rows(int y0, int y1, int band_y0, int band_y1, int size, int &out_y0, int &out_y1)
{
    if (y0 < 0)
        y0 = 0;
    if (y1 > size - 1)
        y1 = size - 1;
    if (y0 < band_y0)
        y0 = band_y0;
    if (y1 > band_y1 - 1)
        y1 = band_y1 - 1;
    if (y0 > y1)
        return false;
    out_y0 = y0;
    out_y1 = y1;
    return true;
}

void BsRenderer::draw_rect_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float hw = fmaxf(0.5f, fabsf(s.w) * 0.5f * scale_);
    const float hh = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
    const bool filled = s.filled != 0;
    const float stroke = fmaxf(1.0f, fabsf(s.extra) * scale_);
    const float rad = filled ? clampf(s.extra * scale_, 0.0f, hw < hh ? hw : hh) : 0.0f;
    const float thr = 0.75f * scale_;

    const float ca = bs::cos_d(s.rot);
    const float sa = bs::sin_d(s.rot);

    const float pad = (filled ? 2.0f : (stroke + 2.0f)) * scale_;
    const float bound_r = bs::hypot2(hw, hh) + pad;
    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(cy - bound_r)), static_cast<int>(ceilf(cy + bound_r)), band_y0_, band_y1_,
                    size_, y0, y1))
        return;
    const int bx0 = (cx - bound_r) > 0.0f ? static_cast<int>(floorf(cx - bound_r)) : 0;
    const int bx1raw = static_cast<int>(ceilf(cx + bound_r));
    const int bx1 = bx1raw < size_ - 1 ? bx1raw : size_ - 1;

    for (int y = y0; y <= y1; ++y)
    {
        const int sx0 = bx0 > spans_[y * 2] ? bx0 : spans_[y * 2];
        const int sx1 = bx1 < spans_[y * 2 + 1] ? bx1 : spans_[y * 2 + 1];
        const float dy = static_cast<float>(y) - cy;
        for (int x = sx0; x <= sx1; ++x)
        {
            const float dx = static_cast<float>(x) - cx;
            const float lx = dx * ca + dy * sa;
            const float ly = -dx * sa + dy * ca;
            float d;
            if (rad <= 0.001f)
            {
                const float ax = fabsf(lx) - hw;
                const float ay = fabsf(ly) - hh;
                d = ax > ay ? ax : ay;
            }
            else
            {
                d = sd_rounded_box(lx, ly, hw, hh, rad);
            }
            if (!filled)
                d = fabsf(d) - stroke * 0.5f;
            if (d < thr)
            {
                const float cov = clampf(thr - d, 0.0f, 1.0f);
                const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                blend_pixel(x, y, s.r, s.g, s.b, alpha);
            }
        }
    }
}

void BsRenderer::draw_ellipse_outline_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float rx = fmaxf(0.5f, fabsf(s.w) * 0.5f * scale_);
    const float ry = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
    const float stroke = fmaxf(1.0f, fabsf(s.extra) * scale_);
    const float thr = 0.75f * scale_;

    const float ia = bs::rcp(rx);
    const float ib = bs::rcp(ry);
    const float ia2 = ia * ia;
    const float ib2 = ib * ib;
    const float min_ab = rx < ry ? rx : ry;

    const float ca = bs::cos_d(s.rot);
    const float sa = bs::sin_d(s.rot);

    const float pad = stroke + 2.0f * scale_;
    const float bound_r = (rx > ry ? rx : ry) + pad;
    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(cy - bound_r)), static_cast<int>(ceilf(cy + bound_r)), band_y0_, band_y1_,
                    size_, y0, y1))
        return;
    const int bx0 = (cx - bound_r) > 0.0f ? static_cast<int>(floorf(cx - bound_r)) : 0;
    const int bx1raw = static_cast<int>(ceilf(cx + bound_r));
    const int bx1 = bx1raw < size_ - 1 ? bx1raw : size_ - 1;

    for (int y = y0; y <= y1; ++y)
    {
        const int sx0 = bx0 > spans_[y * 2] ? bx0 : spans_[y * 2];
        const int sx1 = bx1 < spans_[y * 2 + 1] ? bx1 : spans_[y * 2 + 1];
        const float dy = static_cast<float>(y) - cy;
        for (int x = sx0; x <= sx1; ++x)
        {
            const float dx = static_cast<float>(x) - cx;
            const float lx = dx * ca + dy * sa;
            const float ly = -dx * sa + dy * ca;
            const float mx = lx * ia;
            const float my = ly * ib;
            const float k0 = sqrtf(mx * mx + my * my);
            float d;
            if (k0 < 1e-6f)
            {
                d = -min_ab;
            }
            else
            {
                const float gx = lx * ia2;
                const float gy = ly * ib2;
                const float k1 = sqrtf(gx * gx + gy * gy);
                d = k0 * (k0 - 1.0f) * bs::rcp(k1 > 1e-6f ? k1 : 1e-6f);
            }
            d = fabsf(d) - stroke * 0.5f;
            if (d < thr)
            {
                const float cov = clampf(thr - d, 0.0f, 1.0f);
                const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                blend_pixel(x, y, s.r, s.g, s.b, alpha);
            }
        }
    }
}

void BsRenderer::draw_line_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float half_len = fmaxf(0.5f, fabsf(s.w) * 0.5f * scale_);
    const float half_thick = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
    const float thr = 0.75f * scale_;

    const float ca = bs::cos_d(s.rot);
    const float sa = bs::sin_d(s.rot);
    const float ax = cx - ca * half_len, ay = cy - sa * half_len;
    const float bx = cx + ca * half_len, by = cy + sa * half_len;

    const float pad = half_thick + 2.0f * scale_;
    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(fminf(ay, by) - pad)), static_cast<int>(ceilf(fmaxf(ay, by) + pad)),
                    band_y0_, band_y1_, size_, y0, y1))
        return;
    const int bx0 = (fminf(ax, bx) - pad) > 0.0f ? static_cast<int>(floorf(fminf(ax, bx) - pad)) : 0;
    const int bx1raw = static_cast<int>(ceilf(fmaxf(ax, bx) + pad));
    const int bx1 = bx1raw < size_ - 1 ? bx1raw : size_ - 1;

    for (int y = y0; y <= y1; ++y)
    {
        const int sx0 = bx0 > spans_[y * 2] ? bx0 : spans_[y * 2];
        const int sx1 = bx1 < spans_[y * 2 + 1] ? bx1 : spans_[y * 2 + 1];
        for (int x = sx0; x <= sx1; ++x)
        {
            const float d = sd_segment(static_cast<float>(x), static_cast<float>(y), ax, ay, bx, by) - half_thick;
            if (d < thr)
            {
                const float cov = clampf(thr - d, 0.0f, 1.0f);
                const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                blend_pixel(x, y, s.r, s.g, s.b, alpha);
            }
        }
    }
}

void BsRenderer::draw_triangle_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float hw = fmaxf(1.0f, fabsf(s.w) * 0.5f * scale_);
    const float hh = fmaxf(1.0f, fabsf(s.h) * 0.5f * scale_);
    const float stroke = fmaxf(1.0f, fabsf(s.extra) * scale_);
    const float thr = 0.75f * scale_;

    const float ca = bs::cos_d(s.rot);
    const float sa = bs::sin_d(s.rot);

    const float p0x = 0.0f, p0y = -hh;
    const float p1x = hw, p1y = hh;
    const float p2x = -hw, p2y = hh;

    const float pad = stroke + 2.0f * scale_;
    const float bound_r = bs::hypot2(hw, hh) + pad;
    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(cy - bound_r)), static_cast<int>(ceilf(cy + bound_r)), band_y0_, band_y1_,
                    size_, y0, y1))
        return;
    const int bx0 = (cx - bound_r) > 0.0f ? static_cast<int>(floorf(cx - bound_r)) : 0;
    const int bx1raw = static_cast<int>(ceilf(cx + bound_r));
    const int bx1 = bx1raw < size_ - 1 ? bx1raw : size_ - 1;

    for (int y = y0; y <= y1; ++y)
    {
        const int sx0 = bx0 > spans_[y * 2] ? bx0 : spans_[y * 2];
        const int sx1 = bx1 < spans_[y * 2 + 1] ? bx1 : spans_[y * 2 + 1];
        const float dy = static_cast<float>(y) - cy;
        for (int x = sx0; x <= sx1; ++x)
        {
            const float dx = static_cast<float>(x) - cx;
            const float lx = dx * ca + dy * sa;
            const float ly = -dx * sa + dy * ca;
            float d = sd_triangle(lx, ly, p0x, p0y, p1x, p1y, p2x, p2y);
            d = fabsf(d) - stroke * 0.5f;
            if (d < thr)
            {
                const float cov = clampf(thr - d, 0.0f, 1.0f);
                const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                blend_pixel(x, y, s.r, s.g, s.b, alpha);
            }
        }
    }
}

void BsRenderer::draw_trapezoid_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float hbw = fmaxf(0.5f, fabsf(s.w) * 0.5f * scale_);
    const float htw = fmaxf(0.5f, fabsf(s.extra) * 0.5f * scale_);
    const float hh = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
    const float stroke = 3.0f * scale_;
    const float thr = 0.75f * scale_;

    const float ca = bs::cos_d(s.rot);
    const float sa = bs::sin_d(s.rot);

    const float qx[4] = {-htw, htw, hbw, -hbw};
    const float qy[4] = {-hh, -hh, hh, hh};

    const float pad = (stroke + 2.0f * scale_);
    const float bound_r = bs::hypot2(hbw > htw ? hbw : htw, hh) + pad;
    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(cy - bound_r)), static_cast<int>(ceilf(cy + bound_r)), band_y0_, band_y1_,
                    size_, y0, y1))
        return;
    const int bx0 = (cx - bound_r) > 0.0f ? static_cast<int>(floorf(cx - bound_r)) : 0;
    const int bx1raw = static_cast<int>(ceilf(cx + bound_r));
    const int bx1 = bx1raw < size_ - 1 ? bx1raw : size_ - 1;

    for (int y = y0; y <= y1; ++y)
    {
        const int sx0 = bx0 > spans_[y * 2] ? bx0 : spans_[y * 2];
        const int sx1 = bx1 < spans_[y * 2 + 1] ? bx1 : spans_[y * 2 + 1];
        const float dy = static_cast<float>(y) - cy;
        for (int x = sx0; x <= sx1; ++x)
        {
            const float dx = static_cast<float>(x) - cx;
            const float lx = dx * ca + dy * sa;
            const float ly = -dx * sa + dy * ca;
            float d = sd_quad(lx, ly, qx, qy);
            d = fabsf(d) - stroke * 0.5f;
            if (d < thr)
            {
                const float cov = clampf(thr - d, 0.0f, 1.0f);
                const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                blend_pixel(x, y, s.r, s.g, s.b, alpha);
            }
        }
    }
}

void BsRenderer::draw_arc_sdf(const BsDrawShape &s)
{
    const float cx = s.cx * scale_;
    const float cy = s.cy * scale_;
    const float r = fmaxf(1.0f, fabsf(s.w) * 0.5f * scale_);
    const float half_thick = fmaxf(0.5f, fabsf(s.h) * 0.5f * scale_);
    const float sweep = clampf(s.extra, 0.0f, 360.0f);
    if (sweep < 0.5f)
        return;
    const float thr = 0.75f * scale_;

    const float start_rad = s.rot * bs::kDeg2Rad;
    const float half_sweep = sweep * 0.5f * bs::kDeg2Rad;
    const float mid_rad = start_rad + half_sweep;
    const float cm = bs::cos_r(mid_rad), sm = bs::sin_r(mid_rad);
    const float cs = bs::cos_r(half_sweep), ss = bs::sin_r(half_sweep);

    const float pad = 2.0f * scale_;
    const float r_out = r + half_thick + pad;
    const float r_in = fmaxf(0.0f, r - half_thick - pad);

    int y0, y1;
    if (!clamp_rows(static_cast<int>(floorf(cy - r_out)), static_cast<int>(ceilf(cy + r_out)), band_y0_, band_y1_,
                    size_, y0, y1))
        return;

    for (int y = y0; y <= y1; ++y)
    {
        const float dy = static_cast<float>(y) - cy;
        const float dy2 = dy * dy;
        if (dy2 >= r_out * r_out)
            continue;

        const float xo = sqrtf(r_out * r_out - dy2);
        const float xi = (r_in > 0.0f && dy2 < r_in * r_in) ? sqrtf(r_in * r_in - dy2) : 0.0f;

        const int row_x0 = (cx - xo) > 0.0f ? static_cast<int>(floorf(cx - xo)) : 0;
        const int row_x1raw = static_cast<int>(ceilf(cx + xo));
        const int row_x1 = row_x1raw < size_ - 1 ? row_x1raw : size_ - 1;
        const int sx0 = row_x0 > spans_[y * 2] ? row_x0 : spans_[y * 2];
        const int sx1 = row_x1 < spans_[y * 2 + 1] ? row_x1 : spans_[y * 2 + 1];

        const bool has_hole = xi > 0.0f;
        const int gx0 = static_cast<int>(ceilf(cx - xi));
        const int gx1 = static_cast<int>(floorf(cx + xi));

        for (int part = 0; part < (has_hole ? 2 : 1); ++part)
        {
            const int xa = (part == 0) ? sx0 : (gx1 + 1 > sx0 ? gx1 + 1 : sx0);
            const int xb = (part == 0) ? (has_hole ? (gx0 - 1 < sx1 ? gx0 - 1 : sx1) : sx1) : sx1;
            if (xa > xb)
                continue;
            for (int x = xa; x <= xb; ++x)
            {
                const float dx = static_cast<float>(x) - cx;
                const float lx = dx * cm + dy * sm;
                const float ly = fabsf(-dx * sm + dy * cm);
                float d;
                if (sweep >= 359.5f)
                {
                    d = fabsf(bs::hypot2(lx, ly) - r) - half_thick;
                }
                else if (ss * lx > cs * ly)
                {
                    d = bs::hypot2(lx - r * cs, ly - r * ss) - half_thick;
                }
                else
                {
                    d = fabsf(bs::hypot2(lx, ly) - r) - half_thick;
                }
                if (d < thr)
                {
                    const float cov = clampf(thr - d, 0.0f, 1.0f);
                    const uint32_t alpha = static_cast<uint32_t>(s.a * cov + 0.5f);
                    blend_pixel(x, y, s.r, s.g, s.b, alpha);
                }
            }
        }
    }
}
