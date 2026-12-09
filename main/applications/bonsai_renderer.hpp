// Integer-first band renderer for Pollux Bonsai scenes (ESP32-S3).
//
// Memory / DMA design (internal SRAM is only 512 KB):
//   * No full-screen RGB565 framebuffer, no double frame buffers. The scene
//     is rendered band by band straight into two small internal DMA strip
//     buffers (466 x 40 px RGB565, ~37 KB each).
//   * begin_frame() evaluates/bakes the polygon geometry once per frame;
//     draw_rows() rasterizes only the requested canvas rows into a band.
//   * At RENDER_DIV=2 the band is first rendered at 233 px width inside the
//     DMA buffer, then expanded 2x in place, so the render cost is 1/4.
//   * The panel flush is asynchronous (on_color_trans_done + counting
//     semaphore): while band N is transferred by DMA, the CPU renders band
//     N+1 into the other strip buffer.
//
// Rasterization is integer-first: Q16.16 edges, 4 sub-scanlines per row,
// integer coverage units (1/64 px), integer RGB565 blending. Shapes that are
// cheap to fill as polygons (ellipses, sharp rects, triangles, trapezoids)
// all use that path; only small outlines (rounded rects, capsule lines,
// arcs, unfilled ellipse) use the single-precision SDF fallback.

#pragma once

#include <stdint.h>

// Shape state after expression evaluation, in canvas coordinates (0..466).
struct BsDrawShape {
    uint8_t type;    // bs_shape_type_t
    uint8_t filled;
    float cx;
    float cy;
    float w;
    float h;
    float rot;       // degrees
    float extra;     // rect: corner radius / stroke; arc: sweep; trapezoid: top width
    uint8_t r, g, b, a;
};

class BsRenderer {
public:
    static constexpr int kCanvasSize = 466;
    static constexpr int kMaxShapes = 256;

    BsRenderer() = default;
    ~BsRenderer();
    BsRenderer(const BsRenderer &) = delete;
    BsRenderer &operator=(const BsRenderer &) = delete;

    // Allocate spans / coverage buffers and geometry storage.
    // div = 1 renders at full 466 px width, div = 2 at 233 px width.
    bool init(int div);

    // Bake polygon geometry for all shapes (cheap; once per frame).
    void begin_frame(const BsDrawShape *shapes, int count,
                     uint8_t bg_r, uint8_t bg_g, uint8_t bg_b);

    // Render canvas rows [row0, row1) into `dst` (size_ px wide, RGB565).
    // `dst` must hold (row1 - row0) * size_ pixels.
    void draw_rows(uint16_t *dst, int row0, int row1);

    int size() const { return size_; }
    int div() const { return div_; }
    int last_drawn_pixels() const { return drawn_px_; }

private:
    struct SpanEdge {
        int32_t ymin;  // Q16.16, half-open [ymin, ymax)
        int32_t ymax;
        int32_t x0;    // Q16.16 x at ymin
        int32_t slope; // Q16.16 dx/dy
    };

    struct ShapeGeom {
        int32_t first_edge;
        int32_t edge_count;
        int32_t row_y0;   // first canvas row (pixel, inclusive)
        int32_t row_y1;   // last canvas row (pixel, inclusive)
        uint8_t has_spans;
    };

    void build_geometry();
    int build_polygon_edges(const float *xs, const float *ys, int count, int first_edge);

    void draw_shape_band(int index);
    void rasterize_edges(const ShapeGeom &geom, uint8_t r, uint8_t g, uint8_t b, uint8_t a);

    void draw_rect_sdf(const BsDrawShape &s);
    void draw_ellipse_outline_sdf(const BsDrawShape &s);
    void draw_line_sdf(const BsDrawShape &s);
    void draw_triangle_sdf(const BsDrawShape &s);
    void draw_trapezoid_sdf(const BsDrawShape &s);
    void draw_arc_sdf(const BsDrawShape &s);

    void blend_pixel(int x, int y, uint32_t sr, uint32_t sg, uint32_t sb, uint32_t sa);
    bool ensure_edge_capacity(int32_t needed);

    int size_ = 0;
    int div_ = 1;
    float scale_ = 1.0f;         // internal px per canvas px
    int16_t *spans_ = nullptr;   // [size_][2] visible x-range per row
    uint16_t *cov_row_ = nullptr; // [size_] coverage units 0..256
    ShapeGeom geoms_[kMaxShapes];
    SpanEdge *edges_ = nullptr;  // PSRAM pool, grown on demand
    int32_t edge_capacity_ = 0;

    const BsDrawShape *shapes_ = nullptr;
    int shape_count_ = 0;
    uint8_t bg_r_ = 0, bg_g_ = 0, bg_b_ = 0;
    uint16_t bg565_ = 0;

    uint16_t *dst_ = nullptr;
    int band_y0_ = 0;
    int band_y1_ = 0;
    int drawn_px_ = 0;
};
