#!/usr/bin/env python3
"""Compile a Pollux Bonsai Studio scene YAML into C++ firmware code.

Usage:
    python gen_scene.py <scene.yaml> <out_scene.h> <out_sin_table.h>

Expressions are compiled at *build time* (here) into single-precision C++
expressions evaluated by tools/gen_scene.py; GCC then constant-folds literal
subexpressions. The firmware never parses expression strings.

Math is single precision with:
  * a 1024-entry sine lookup table + linear interpolation (radians/degrees)
  * literal divisors folded into multiplies, dynamic ones via bs::divf (no
    soft-float divider)
  * integer-first rasterization downstream (scene values stay floats here;
    the renderer converts geometry to Q16 fixed point once per shape).

Requires PyYAML (ships with the ESP-IDF python venv):
    C:\\Espressif\\tools\\python\\v6.1.1\\venv\\Scripts\\python.exe ^
        tools\\gen_scene.py scenes\\current_bonsai_v2.yaml ^
        main\\bonsai_scene_data.h main\\bonsai_sin_table.h
"""

import math
import re
import sys

try:
    import yaml
except ImportError:  # pragma: no cover - guidance only
    sys.stderr.write(
        "PyYAML is required. Run with the ESP-IDF python venv, e.g.\n"
        "  C:\\Espressif\\tools\\python\\v6.1.1\\venv\\Scripts\\python.exe "
        "tools\\gen_scene.py scenes\\current_bonsai_v2.yaml "
        "main\\bonsai_scene_data.h main\\bonsai_sin_table.h\n"
    )
    raise

PROPS = ["x", "y", "w", "h", "rot", "extra", "r", "g", "b", "a"]

TYPE_IDS = {
    "rect": "BS_SHAPE_RECT",
    "ellipse": "BS_SHAPE_ELLIPSE",
    "line": "BS_SHAPE_LINE",
    "triangle": "BS_SHAPE_TRIANGLE",
    "arc": "BS_SHAPE_ARC",
    "trapezoid": "BS_SHAPE_TRAPEZOID",
}

VARS = {"time", "time_s", "pitch", "roll", "yaw", "ax", "ay", "az",
        "gx", "gy", "gz", "shake", "encoder"}

SIN_TABLE_SIZE = 1024


# --------------------------------------------------------------------------
# expression compiler: tokenize -> parse -> emit C++ floats
# --------------------------------------------------------------------------

class ExprError(Exception):
    pass


TOKEN_RE = re.compile(
    r"""
    \$\{[^}]*\}
  | (?:\d+\.\d*|\.\d+|\d+)(?:[eE][+-]?\d+)?
  | [A-Za-z_][A-Za-z0-9_]*
  | \<= | \>= | == | != | && | \|\|
  | [+\-*/%^!<>?:(),]
  | \s+
    """,
    re.VERBOSE,
)


def tokenize(src):
    tokens = []
    pos = 0
    while pos < len(src):
        m = TOKEN_RE.match(src, pos)
        if not m:
            raise ExprError(f"unexpected character {src[pos]!r}")
        text = m.group(0)
        pos = m.end()
        if text.isspace():
            continue
        if text.startswith("${"):
            tokens.append(("var", text[2:-1].strip()))
        elif re.match(r"^(?:\d+\.\d*|\.\d+|\d+)(?:[eE][+-]?\d+)?$", text):
            tokens.append(("num", float(text)))
        elif re.match(r"^[A-Za-z_]", text):
            tokens.append(("ident", text))
        else:
            tokens.append(("op", text))
    tokens.append(("end", None))
    return tokens


class Parser:
    def __init__(self, tokens):
        self.toks = tokens
        self.pos = 0

    def peek(self):
        return self.toks[self.pos]

    def take(self):
        tok = self.toks[self.pos]
        self.pos += 1
        return tok

    def accept(self, value):
        kind, val = self.peek()
        if kind == "op" and val == value:
            self.pos += 1
            return True
        return False

    def expect(self, value):
        if not self.accept(value):
            raise ExprError(f"expected {value!r}")

    def parse(self):
        node = self.parse_ternary()
        if self.peek()[0] != "end":
            raise ExprError(f"unexpected trailing token {self.peek()[1]!r}")
        return node

    def parse_ternary(self):
        cond = self.parse_or()
        if self.accept("?"):
            t = self.parse_ternary()
            self.expect(":")
            f = self.parse_ternary()
            return ("tern", cond, t, f)
        return cond

    def parse_or(self):
        lhs = self.parse_and()
        while self.accept("||"):
            lhs = ("bin", "||", lhs, self.parse_and())
        return lhs

    def parse_and(self):
        lhs = self.parse_equality()
        while self.accept("&&"):
            lhs = ("bin", "&&", lhs, self.parse_equality())
        return lhs

    def parse_equality(self):
        lhs = self.parse_comparison()
        while True:
            kind, val = self.peek()
            if kind == "op" and val in ("==", "!="):
                self.take()
                lhs = ("bin", val, lhs, self.parse_comparison())
            else:
                return lhs

    def parse_comparison(self):
        lhs = self.parse_additive()
        while True:
            kind, val = self.peek()
            if kind == "op" and val in ("<", "<=", ">", ">="):
                self.take()
                lhs = ("bin", val, lhs, self.parse_additive())
            else:
                return lhs

    def parse_additive(self):
        lhs = self.parse_multiplicative()
        while True:
            kind, val = self.peek()
            if kind == "op" and val in ("+", "-"):
                self.take()
                lhs = ("bin", val, lhs, self.parse_multiplicative())
            else:
                return lhs

    def parse_multiplicative(self):
        lhs = self.parse_power()
        while True:
            kind, val = self.peek()
            if kind == "op" and val in ("*", "/", "%"):
                self.take()
                lhs = ("bin", val, lhs, self.parse_power())
            else:
                return lhs

    def parse_power(self):
        base = self.parse_unary()
        if self.accept("^"):
            return ("bin", "^", base, self.parse_power())
        return base

    def parse_unary(self):
        if self.accept("+"):
            return self.parse_unary()
        if self.accept("-"):
            return ("neg", self.parse_unary())
        if self.accept("!"):
            return ("not", self.parse_unary())
        return self.parse_primary()

    def parse_primary(self):
        kind, val = self.peek()
        if kind == "num":
            self.take()
            return ("num", val)
        if kind == "var":
            self.take()
            return ("var", val)
        if kind == "ident":
            self.take()
            name = val.lower()
            if self.accept("("):
                args = []
                if not self.accept(")"):
                    while True:
                        args.append(self.parse_ternary())
                        if self.accept(","):
                            continue
                        self.expect(")")
                        break
                return ("call", name, args)
            if name == "pi":
                return ("num", math.pi)
            if name == "tau":
                return ("num", 2.0 * math.pi)
            if name == "e":
                return ("num", math.e)
            raise ExprError(f"unknown identifier {val!r}")
        if self.accept("("):
            inner = self.parse_ternary()
            self.expect(")")
            return inner
        raise ExprError("expected value, ${variable} or expression")


def float_lit(value):
    text = format(float(value), ".9g")
    if "." not in text and "e" not in text and "E" not in text and "inf" not in text:
        text += ".0"
    return f"({text}f)"


def compile_expr(src, base_value):
    src = (src or "").strip()
    if not src:
        return None
    node = Parser(tokenize(src)).parse()
    return emit(node, float_lit(base_value))


FUNCS = {
    "sin": ("bs::sin_r", 1),
    "cos": ("bs::cos_r", 1),
    "tan": ("bs::tan_r", 1),
    "asin": ("asinf", 1),
    "acos": ("acosf", 1),
    "atan": ("atanf", 1),
    "atan2": ("atan2f", 2),
    "sinh": ("sinhf", 1),
    "cosh": ("coshf", 1),
    "tanh": ("tanhf", 1),
    "sind": ("bs::sin_d", 1),
    "cosd": ("bs::cos_d", 1),
    "tand": ("bs::tan_d", 1),
    "rad": ("bs::radf", 1),
    "deg2rad": ("bs::radf", 1),
    "deg": ("bs::degf", 1),
    "rad2deg": ("bs::degf", 1),
    "sqrt": ("sqrtf", 1),
    "cbrt": ("cbrtf", 1),
    "exp": ("expf", 1),
    "log": ("bs::log_safe", 1),
    "ln": ("bs::log_safe", 1),
    "log10": ("bs::log10_safe", 1),
    "log2": ("bs::log2_safe", 1),
    "hypot": ("bs::hypot2", 2),
    "abs": ("fabsf", 1),
    "fabs": ("fabsf", 1),
    "floor": ("floorf", 1),
    "ceil": ("ceilf", 1),
    "round": ("roundf", 1),
    "trunc": ("truncf", 1),
    "frac": ("bs::fracf", 1),
    "sign": ("bs::signf", 1),
    "pow": ("powf", 2),
    "mod": ("bs::fmod_f", 2),
    "fmod": ("bs::fmod_f", 2),
    "min": ("bs::minf", 2),
    "max": ("bs::maxf", 2),
    "clamp": ("bs::clamp3", 3),
    "lerp": ("bs::lerpf", 3),
    "mix": ("bs::lerpf", 3),
    "step": ("bs::stepf", 2),
    "smoothstep": ("bs::smoothstep3", 3),
    "pingpong": ("bs::pingpong", 2),
    "wave": ("bs::wavef", 1),
    "noise": ("bs::noise1d", 1),
}


def emit(node, base_lit):
    kind = node[0]

    if kind == "num":
        return float_lit(node[1])

    if kind == "var":
        name = node[1]
        if name == "base":
            return base_lit
        if name in VARS:
            return f"v.{name}"
        sys.stderr.write(f"warning: unknown variable ${{{name}}} -> 0.0f\n")
        return float_lit(0.0)

    if kind == "neg":
        return f"(-({emit(node[1], base_lit)}))"

    if kind == "not":
        a = emit(node[1], base_lit)
        return f"((fabsf({a}) < 1e-12f) ? 1.0f : 0.0f)"

    if kind == "tern":
        c = emit(node[1], base_lit)
        t = emit(node[2], base_lit)
        f = emit(node[3], base_lit)
        return f"((fabsf({c}) > 1e-12f) ? ({t}) : ({f}))"

    if kind == "bin":
        op, left, right = node[1], node[2], node[3]
        lhs = emit(left, base_lit)
        rhs = emit(right, base_lit)

        if op in ("+", "-", "*"):
            return f"(({lhs}) {op} ({rhs}))"
        if op == "/":
            # Fold literal divisors into a multiply (no runtime divider).
            if left[0] == "num" and right[0] == "num" and right[1] != 0.0:
                return float_lit(left[1] / right[1])
            if right[0] == "num":
                if right[1] == 0.0:
                    return float_lit(0.0)
                return f"(({lhs}) * {float_lit(1.0 / right[1])})"
            return f"bs::divf({lhs}, {rhs})"
        if op == "%":
            return f"bs::fmod_f({lhs}, {rhs})"
        if op == "^":
            return f"powf({lhs}, {rhs})"
        if op in ("<", "<=", ">", ">="):
            return f"((({lhs}) {op} ({rhs})) ? 1.0f : 0.0f)"
        if op == "==":
            return f"((fabsf(({lhs}) - ({rhs})) < 1e-9f) ? 1.0f : 0.0f)"
        if op == "!=":
            return f"((fabsf(({lhs}) - ({rhs})) >= 1e-9f) ? 1.0f : 0.0f)"
        if op == "&&":
            return (f"((fabsf({lhs}) > 1e-12f && fabsf({rhs}) > 1e-12f)"
                    f" ? 1.0f : 0.0f)")
        if op == "||":
            return (f"((fabsf({lhs}) > 1e-12f || fabsf({rhs}) > 1e-12f)"
                    f" ? 1.0f : 0.0f)")
        raise ExprError(f"unsupported operator {op!r}")

    if kind == "call":
        name, args = node[1], node[2]
        if name not in FUNCS:
            raise ExprError(f"unknown function {name!r}")
        cname, arity = FUNCS[name]
        if len(args) != arity:
            raise ExprError(f"{name}() expects {arity} arguments")
        emitted = [emit(a, base_lit) for a in args]
        return f"{cname}({', '.join(emitted)})"

    raise ExprError(f"unsupported node {kind!r}")


# --------------------------------------------------------------------------
# C++ emission
# --------------------------------------------------------------------------

def c_string(text):
    out = ['"']
    for ch in text:
        if ch == "\\":
            out.append("\\\\")
        elif ch == '"':
            out.append('\\"')
        elif ch == "\n":
            out.append("\\n")
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


def gen_sin_table(path):
    lines = []
    lines.append("// Auto-generated by tools/gen_scene.py - sine lookup table.")
    lines.append("#pragma once")
    lines.append("")
    lines.append(f"#define BS_SIN_TABLE_SIZE {SIN_TABLE_SIZE}")
    lines.append("")
    lines.append("// sin(2*pi*i/N) for i in [0, N]; BS_SIN_TABLE[N] == BS_SIN_TABLE[0].")
    lines.append(f"static const float BS_SIN_TABLE[BS_SIN_TABLE_SIZE + 1] = {{")
    values = []
    for i in range(SIN_TABLE_SIZE + 1):
        v = math.sin(2.0 * math.pi * i / SIN_TABLE_SIZE)
        text = format(v, ".9g")
        if "." not in text and "e" not in text:
            text += ".0"
        values.append(f"{text}f")
    for i in range(0, len(values), 8):
        lines.append("    " + ", ".join(values[i:i + 8]) + ",")
    lines.append("};")
    lines.append("")
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(lines))


def main():
    if len(sys.argv) != 4:
        sys.stderr.write(__doc__)
        return 2
    src_path, out_path, table_path = sys.argv[1], sys.argv[2], sys.argv[3]

    with open(src_path, "r", encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    root = doc.get("pollux_bonsai")
    if root is None:
        raise SystemExit("missing top-level 'pollux_bonsai' key")

    canvas = root.get("canvas", {})
    width = int(canvas.get("width", 466))
    height = int(canvas.get("height", 466))
    bg_r = int(canvas.get("bg_r", 10))
    bg_g = int(canvas.get("bg_g", 14))
    bg_b = int(canvas.get("bg_b", 24))
    title = str(root.get("title", "Pollux Bonsai"))
    shapes = root.get("shapes", [])

    gen_sin_table(table_path)

    out = []
    out.append("// Auto-generated by tools/gen_scene.py from a Pollux Bonsai Studio scene.")
    out.append(f"// Scene: {title}")
    out.append("// Expressions are compiled to single-precision C++ at build time;")
    out.append("// GCC constant-folds literal subexpressions. Do not edit by hand.")
    out.append("#pragma once")
    out.append("")
    out.append("#include <stdint.h>")
    out.append("")
    out.append('#include "bonsai_math.h"')
    out.append("")
    out.append(f"#define BONSAI_CANVAS_WIDTH  {width}")
    out.append(f"#define BONSAI_CANVAS_HEIGHT {height}")
    out.append(f"#define BONSAI_BG_R {bg_r}")
    out.append(f"#define BONSAI_BG_G {bg_g}")
    out.append(f"#define BONSAI_BG_B {bg_b}")
    out.append("")
    out.append("typedef enum {")
    out.append("    BS_SHAPE_RECT = 0,")
    out.append("    BS_SHAPE_ELLIPSE = 1,")
    out.append("    BS_SHAPE_LINE = 2,")
    out.append("    BS_SHAPE_TRIANGLE = 3,")
    out.append("    BS_SHAPE_ARC = 4,")
    out.append("    BS_SHAPE_TRAPEZOID = 5,")
    out.append("} bs_shape_type_t;")
    out.append("")
    out.append("typedef enum {")
    out.append("    BS_PROP_X = 0,")
    out.append("    BS_PROP_Y,")
    out.append("    BS_PROP_W,")
    out.append("    BS_PROP_H,")
    out.append("    BS_PROP_ROT,")
    out.append("    BS_PROP_EXTRA,")
    out.append("    BS_PROP_R,")
    out.append("    BS_PROP_G,")
    out.append("    BS_PROP_B,")
    out.append("    BS_PROP_A,")
    out.append("    BS_PROP_COUNT")
    out.append("} bs_prop_t;")
    out.append("")
    out.append("typedef struct {")
    out.append("    const char *name;")
    out.append("    uint8_t type;")
    out.append("    uint8_t visible;")
    out.append("    uint8_t filled;")
    out.append("    float init[BS_PROP_COUNT];")
    out.append("} bs_shape_desc_t;")
    out.append("")
    out.append(f"#define BONSAI_SHAPE_COUNT {len(shapes)}")
    out.append("")
    out.append("static const bs_shape_desc_t k_bonsai_shapes[BONSAI_SHAPE_COUNT] = {")

    inits = []
    for shape in shapes:
        name = str(shape.get("name", "shape"))
        stype = str(shape.get("type", "rect"))
        if stype not in TYPE_IDS:
            raise SystemExit(f"unknown shape type: {stype}")
        visible = 1 if shape.get("visible", True) else 0
        filled = 1 if shape.get("filled", True) else 0
        props = shape.get("props", {}) or {}

        props_spec = {}
        init_vals = []
        for prop in PROPS:
            spec = props.get(prop) or {}
            init = float(spec.get("init", 0.0))
            props_spec[prop] = (init, str(spec.get("expr", "") or ""))
            init_vals.append(f"{init:.4f}f")
        inits.append(props_spec)

        out.append("    {")
        out.append(f"        .name = {c_string(name)},")
        out.append(f"        .type = {TYPE_IDS[stype]},")
        out.append(f"        .visible = {visible},")
        out.append(f"        .filled = {filled},")
        out.append("        .init = {" + ", ".join(init_vals) + "},")
        out.append("    },")

    out.append("};")
    out.append("")
    out.append("// Evaluate every property of one shape against the live variables.")
    out.append("// out[] is filled in BS_PROP_* order; properties without an expression")
    out.append("// get their authored init value (compile-time constant here).")

    for i, shape in enumerate(shapes):
        props_spec = inits[i]
        out.append("")
        out.append(f"static inline void bs_eval_shape_{i}(const BsVars &v, float *out) {{")
        out.append("    (void)v;")
        for prop_idx, prop in enumerate(PROPS):
            init, expr = props_spec[prop]
            compiled = compile_expr(expr, init) if expr else None
            if compiled is None:
                compiled = float_lit(init)
            out.append(f"    out[BS_PROP_{prop.upper()}] = {compiled};")
        out.append("}")

    out.append("")
    out.append("typedef void (*bs_eval_fn_t)(const BsVars &, float *);")
    out.append("static const bs_eval_fn_t k_bonsai_eval[BONSAI_SHAPE_COUNT] = {")
    for i in range(len(shapes)):
        out.append(f"    bs_eval_shape_{i},")
    out.append("};")
    out.append("")

    with open(out_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(out))

    print(f"generated {out_path}: {len(shapes)} shapes, canvas {width}x{height}; "
          f"sin table -> {table_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
