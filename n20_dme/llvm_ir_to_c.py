#!/usr/bin/env python3
"""32-bit LE LLVM-IR (.ll) -> freestanding C99 transpiler for TC1797.

Lowers `rustc --target riscv32i-unknown-none-elf -C opt-level=2 --emit=llvm-ir`
output into freestanding C99 suitable for:
    tricore-elf-gcc -mcpu=tc1797 -O2 -ffreestanding -nostdlib

Supports:
  - Global constant & mutable byte arrays (`[N x i8]`, `c"..."`, `zeroinitializer`)
  - Signed/unsigned integer ops, casts, icmp, select, volatile/non-volatile loads & stores
  - `alloca`, `getelementptr` (instruction & constant expression)
  - SSA `phi` nodes (simultaneous edge-copy lowering using block-scoped temps)
  - `br`, conditional `br i1`, multi-line `switch`
  - `call` / `tail call` & LLVM intrinsics (smin, smax, umin, umax, abs, bswap, memset, memcpy, lifetime.*)
"""

from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple

INT_CTYPE = {
    "i1": "uint8_t",
    "i8": "uint8_t",
    "i16": "uint16_t",
    "i32": "uint32_t",
    "i64": "uint64_t",
    "ptr": "uintptr_t",
    "void": "void",
}

SIGNED_CTYPE = {
    "i1": "int8_t",
    "i8": "int8_t",
    "i16": "int16_t",
    "i32": "int32_t",
    "i64": "int64_t",
}


def c_ident(name: str) -> str:
    name = name.lstrip("%@")
    name = name.replace(".", "_d_")
    name = re.sub(r"[^A-Za-z0-9_]", "_", name)
    if name and name[0].isdigit():
        name = "v_" + name
    # Avoid C keywords
    if name in ("auto", "break", "case", "char", "const", "continue", "default",
                "do", "double", "else", "enum", "extern", "float", "for", "goto",
                "if", "inline", "int", "long", "register", "restrict", "return",
                "short", "signed", "sizeof", "static", "struct", "switch",
                "typedef", "union", "unsigned", "void", "volatile", "while"):
        name = "v_" + name
    return name


def c_type(ty: str) -> str:
    ty = ty.strip()
    if ty in INT_CTYPE:
        return INT_CTYPE[ty]
    if ty.endswith("*"):
        return "uintptr_t"
    raise ValueError(f"Unsupported LLVM type: {ty}")


def c_signed(ty: str) -> str:
    ty = ty.strip()
    if ty in SIGNED_CTYPE:
        return SIGNED_CTYPE[ty]
    raise ValueError(f"Unsupported signed LLVM type: {ty}")


def llvm_type_size(ty: str) -> int:
    ty = ty.strip()
    if ty in ("i1", "i8"):
        return 1
    if ty == "i16":
        return 2
    if ty in ("i32", "ptr"):
        return 4
    if ty == "i64":
        return 8
    m = re.match(r"^\[\s*(\d+)\s*x\s*(.+)\s*\]$", ty)
    if m:
        return int(m.group(1)) * llvm_type_size(m.group(2))
    raise ValueError(f"Cannot compute sizeof LLVM type: {ty}")


def split_top_level(s: str, sep: str = ",") -> List[str]:
    parts, cur, depth = [], [], 0
    in_str = False
    i = 0
    while i < len(s):
        ch = s[i]
        if ch == '"' and (i == 0 or s[i - 1] != "\\"):
            in_str = not in_str
            cur.append(ch)
        elif not in_str:
            if ch in "([<{":
                depth += 1
                cur.append(ch)
            elif ch in ")]>}":
                depth -= 1
                cur.append(ch)
            elif ch == sep and depth == 0:
                parts.append("".join(cur).strip())
                cur = []
            else:
                cur.append(ch)
        else:
            cur.append(ch)
        i += 1
    if cur:
        parts.append("".join(cur).strip())
    return parts


def parse_operand(expr: str, ty: str = "i32") -> str:
    expr = expr.strip()
    # Strip trailing metadata if not inside parens
    expr = re.sub(r",\s*![A-Za-z0-9_]+.*$", "", expr).strip()
    if expr.startswith("%"):
        return c_ident(expr)
    if expr.startswith("@"):
        return f"(uintptr_t)&{c_ident(expr)}[0]"
    if expr == "null":
        return "0u"
    if expr == "true":
        return "1u"
    if expr == "false":
        return "0u"
    if expr in ("undef", "poison"):
        return "0u"
    # Constant expression: inttoptr (i32 -268435456 to ptr)
    m = re.match(r"^inttoptr\s*\(\s*(i\d+)\s+(-?\d+)\s+to\s+ptr\s*\)$", expr)
    if m:
        val = int(m.group(2)) & 0xFFFFFFFF
        return f"(uintptr_t)0x{val:08X}u"
    # Constant expression: getelementptr [inbounds] [nuw|nusw] (<ty>, ptr <base>, <ity> <idx>)
    m = re.match(
        r"^getelementptr(?:\s+(?:inbounds|nuw|nusw))*\s*\((.+)\)$",
        expr,
    )
    if m:
        args = split_top_level(m.group(1))
        elem_sz = llvm_type_size(args[0])
        base_toks = args[1].split(None, 1)
        base_c = parse_operand(base_toks[1], "ptr")
        off_expr = base_c
        for idx_arg in args[2:]:
            ity, ival = idx_arg.split(None, 1)
            idx_c = parse_operand(ival, ity)
            if elem_sz == 1:
                off_expr = f"(uintptr_t)(({off_expr}) + (uintptr_t)({c_signed(ity)})({idx_c}))"
            else:
                off_expr = f"(uintptr_t)(({off_expr}) + (uintptr_t)((int32_t)({c_signed(ity)})({idx_c}) * {elem_sz}))"
        return off_expr
    # Integer literal
    if re.match(r"^-?\d+$", expr):
        v = int(expr)
        if ty == "i64":
            return f"0x{(v & 0xFFFFFFFFFFFFFFFF):X}ULL"
        if v < 0:
            return f"({c_type(ty)})({v})"
        return f"{v}u"
    raise ValueError(f"Unsupported operand: {expr!r}")


def parse_llvm_c_string(s: str) -> bytes:
    """Decode LLVM IR c"..." byte literal (\\XX hex escapes)."""
    assert s.startswith('c"') and s.endswith('"'), f"Bad LLVM c-string: {s!r}"
    inner = s[2:-1]
    out = bytearray()
    i = 0
    while i < len(inner):
        if inner[i] == "\\":
            if i + 1 < len(inner) and inner[i + 1] == "\\":
                out.append(0x5C)
                i += 2
            elif i + 2 < len(inner):
                out.append(int(inner[i + 1 : i + 3], 16))
                i += 3
            else:
                out.append(ord(inner[i]))
                i += 1
        else:
            out.append(ord(inner[i]))
            i += 1
    return bytes(out)


def parse_global(line: str) -> str:
    """Lower `@name = ... [constant|global] [N x i8] <init>, align A` and `external` decls."""
    m_ext = re.match(
        r"^@([A-Za-z0-9_$.]+)\s*=\s*external\b.*?\b(constant|global)\b",
        line,
    )
    if m_ext:
        gname = c_ident(m_ext.group(1))
        return f"extern const uint8_t {gname}[];"

    m = re.match(
        r"^@([A-Za-z0-9_$.]+)\s*=\s*(.+?)\s+(constant|global)\s+\[\s*(\d+)\s*x\s*i8\s*\]\s+(.+)$",
        line,
    )
    if not m:
        return f"/* skipped global: {line[:80]} */"
    gname = c_ident(m.group(1))
    is_const = m.group(3) == "constant"
    nbytes = int(m.group(4))
    rest = m.group(5)

    # Extract alignment if present
    align_m = re.search(r",\s*align\s+(\d+)", rest)
    align = int(align_m.group(1)) if align_m else 4
    init_part = re.sub(r",\s*(?:align\s+\d+|![A-Za-z0-9_]+).*$", "", rest).strip()

    qual = "static const " if is_const else "static "
    attr = f"__attribute__((aligned({align})))"

    if init_part == "zeroinitializer":
        return f"{qual}uint8_t {gname}[{nbytes}] {attr} = {{0}};"
    if init_part.startswith('c"'):
        raw = parse_llvm_c_string(init_part)
        hex_vals = ", ".join(f"0x{b:02X}u" for b in raw)
        return f"{qual}uint8_t {gname}[{nbytes}] {attr} = {{{hex_vals}}};"
    raise ValueError(f"Unsupported global initializer for @{gname}: {init_part[:80]}")


def strip_param_attrs(param: str) -> Tuple[str, str]:
    """Parse parameter like `ptr noalias noundef align 4 sret([80 x i8]) %_0` -> ('ptr', '_0')."""
    s = param.strip()
    # First token is type
    m = re.match(r"^(ptr|i\d+)\b", s)
    if not m:
        raise ValueError(f"Cannot parse param type: {param!r}")
    ty = m.group(1)
    # Last token is %name (or unnamed if omitted in declaration)
    m_name = re.search(r"(%[A-Za-z0-9_.$-]+)\s*$", s)
    name = c_ident(m_name.group(1)) if m_name else "arg"
    return ty, name


def parse_fn_signature(header: str) -> Tuple[str, str, List[Tuple[str, str]]]:
    m = re.match(
        r"^define\s+.*?\b(void|ptr|i\d+)\s+@([A-Za-z0-9_$.]+)\s*\((.*)\)",
        header,
    )
    if not m:
        raise ValueError(f"Cannot parse function header: {header}")
    ret_ty = m.group(1)
    fn_name = c_ident(m.group(2))
    # Trim trailing attrs after matching closing paren of parameter list
    p_start = header.index("(", header.index("@" + m.group(2)))
    depth = 0
    p_end = p_start
    for idx in range(p_start, len(header)):
        if header[idx] == "(":
            depth += 1
        elif header[idx] == ")":
            depth -= 1
            if depth == 0:
                p_end = idx
                break
    params_str = header[p_start + 1 : p_end].strip()
    params: List[Tuple[str, str]] = []
    if params_str:
        for p in split_top_level(params_str):
            pty, pname = strip_param_attrs(p)
            params.append((pty, pname))
    return ret_ty, fn_name, params


def format_fn_sig(ret_ty: str, fn_name: str, params: List[Tuple[str, str]]) -> str:
    p_str = ", ".join(f"{c_type(pty)} {pname}" for pty, pname in params) if params else "void"
    return f"{c_type(ret_ty)} {fn_name}({p_str})"


def parse_call_arg(arg_str: str) -> Tuple[str, str]:
    """Parse call argument like `i32 noundef %a` or `ptr nonnull align 4 %s` -> (ty, c_expr)."""
    s = arg_str.strip()
    m = re.match(r"^(ptr|i\d+)\s+(.+)$", s)
    if not m:
        raise ValueError(f"Cannot parse call arg: {arg_str!r}")
    ty = m.group(1)
    rest = m.group(2).strip()
    # Strip parameter attributes before the actual operand
    # Operands start with %, @, -, digit, true, false, null, undef, poison, inttoptr, getelementptr
    while True:
        m_attr = re.match(
            r"^(?:noundef|nonnull|readonly|writeonly|noalias|nocapture|nofree|immarg|"
            r"signext|zeroext|returned|dead_on_unwind|writable|"
            r"align\s+\d+|dereferenceable\s*\(\s*\d+\s*\)|"
            r"sret\s*\([^)]*\)|captures\s*\([^)]*\)|range\s*\([^)]*\))\s+(.+)$",
            rest,
        )
        if m_attr:
            rest = m_attr.group(1).strip()
        else:
            break
    return ty, parse_operand(rest, ty)


def parse_define(header: str, body_lines: List[str]) -> str:
    ret_ty, fn_name, params = parse_fn_signature(header)
    sig = format_fn_sig(ret_ty, fn_name, params)

    # Pass 1: Collapse multi-line switch statements and group instructions by basic block,
    # collecting all phi nodes per target block so we can emit exact edge copies.
    blocks: List[Tuple[str, List[str]]] = []
    cur_label = "entry"
    cur_insns: List[str] = []

    idx = 0
    while idx < len(body_lines):
        line = body_lines[idx].split(";")[0].strip()
        idx += 1
        if not line:
            continue
        m_lbl = re.match(r"^([A-Za-z0-9_.$-]+):$", line)
        if m_lbl:
            if cur_insns or blocks:
                blocks.append((cur_label, cur_insns))
            cur_label = c_ident(m_lbl.group(1))
            cur_insns = []
            continue
        # Multi-line switch
        if line.startswith("switch ") and line.endswith("["):
            sw_lines = [line]
            while idx < len(body_lines):
                sline = body_lines[idx].split(";")[0].strip()
                idx += 1
                sw_lines.append(sline)
                if sline == "]":
                    break
            cur_insns.append(" ".join(sw_lines))
            continue
        cur_insns.append(line)
    blocks.append((cur_label, cur_insns))

    # Map: target_block -> list of (dst_var, phi_ty, {pred_block: c_expr})
    phi_map: Dict[str, List[Tuple[str, str, Dict[str, str]]]] = {}
    decls: List[str] = []
    declared: set[str] = {pname for _, pname in params}

    def declare(var: str, ty: str):
        if var not in declared:
            declared.add(var)
            decls.append(f"    {c_type(ty)} {var};")

    for blk_lbl, insns in blocks:
        for line in insns:
            m_phi = re.match(r"^(%[A-Za-z0-9_.$-]+)\s*=\s*phi\s+(i\d+|ptr)\s+(.+)$", line)
            if m_phi:
                dst = c_ident(m_phi.group(1))
                pty = m_phi.group(2)
                declare(dst, pty)
                entries: Dict[str, str] = {}
                for pair in split_top_level(m_phi.group(3), ","):
                    pair = pair.strip()
                    assert pair.startswith("[") and pair.endswith("]"), f"Bad phi pair: {pair}"
                    inner = pair[1:-1].strip()
                    parts = split_top_level(inner, ",")
                    val_c = parse_operand(parts[0], pty)
                    pred_lbl = c_ident(parts[1].strip())
                    entries[pred_lbl] = val_c
                phi_map.setdefault(blk_lbl, []).append((dst, pty, entries))

    def emit_phi_and_goto(pred_lbl: str, target_lbl: str, indent: str = "    ") -> str:
        phis = phi_map.get(target_lbl, [])
        copies = []
        for k, (dst, pty, entries) in enumerate(phis):
            if pred_lbl in entries:
                copies.append((k, dst, pty, entries[pred_lbl]))
        if not copies:
            return f"{indent}goto {target_lbl};"
        tmps = " ".join(f"{c_type(pty)} _pt{k} = {val_c};" for k, _, pty, val_c in copies)
        assigns = " ".join(f"{dst} = _pt{k};" for k, dst, _, _ in copies)
        return f"{indent}{{ {tmps} {assigns} }} goto {target_lbl};"

    # Pass 2: Emit C statements for each basic block
    stmts: List[str] = []
    for blk_lbl, insns in blocks:
        if blk_lbl != "entry" or insns:
            stmts.append(f"{blk_lbl}:;")
        for line in insns:
            # Skip phi nodes (already lowered into incoming edges)
            if re.match(r"^%[A-Za-z0-9_.$-]+\s*=\s*phi\s+", line):
                continue

            # ret
            if re.match(r"^ret\s+void\b", line):
                stmts.append("    return;")
                continue
            m_ret = re.match(r"^ret\s+(i\d+|ptr)\s+(.+)$", line)
            if m_ret:
                rty, rval = m_ret.group(1), m_ret.group(2)
                stmts.append(f"    return {parse_operand(rval, rty)};")
                continue

            # store [volatile] <ty> <val>, ptr <ptr>[, align N]
            m_st = re.match(
                r"^store\s+(volatile\s+)?(i\d+|ptr)\s+(.+?),\s*ptr\s+(.+?)(?:,\s*align\s+\d+)?(?:\s*,.*)?$",
                line,
            )
            if m_st:
                vol = "volatile " if m_st.group(1) else ""
                sty, sval, sptr = m_st.group(2), m_st.group(3), m_st.group(4)
                ct = c_type(sty)
                stmts.append(
                    f"    *({vol}{ct} *)({parse_operand(sptr, 'ptr')}) = ({ct})({parse_operand(sval, sty)});"
                )
                continue

            # br label %dst
            m_br = re.match(r"^br\s+label\s+%([A-Za-z0-9_.$-]+)", line)
            if m_br:
                stmts.append(emit_phi_and_goto(blk_lbl, c_ident(m_br.group(1))))
                continue

            # br i1 %cond, label %t, label %f
            m_cbr = re.match(
                r"^br\s+i1\s+([^,]+),\s*label\s+%([A-Za-z0-9_.$-]+),\s*label\s+%([A-Za-z0-9_.$-]+)",
                line,
            )
            if m_cbr:
                cond = parse_operand(m_cbr.group(1), "i1")
                t_lbl, f_lbl = c_ident(m_cbr.group(2)), c_ident(m_cbr.group(3))
                t_code = emit_phi_and_goto(blk_lbl, t_lbl, "")
                f_code = emit_phi_and_goto(blk_lbl, f_lbl, "")
                stmts.append(f"    if ({cond}) {{ {t_code} }} else {{ {f_code} }}")
                continue

            # switch <ty> <val>, label %default [ <ty> <c0>, label %l0 ... ]
            m_sw = re.match(
                r"^switch\s+(i\d+)\s+([^,]+),\s*label\s+%([A-Za-z0-9_.$-]+)\s*\[(.*)\]$",
                line,
            )
            if m_sw:
                sw_ty, sw_val, def_lbl, cases_str = (
                    m_sw.group(1),
                    parse_operand(m_sw.group(2), m_sw.group(1)),
                    c_ident(m_sw.group(3)),
                    m_sw.group(4).strip(),
                )
                stmts.append(f"    switch (({c_type(sw_ty)})({sw_val})) {{")
                for cm in re.finditer(r"(i\d+)\s+(-?\d+),\s*label\s+%([A-Za-z0-9_.$-]+)", cases_str):
                    cval = parse_operand(cm.group(2), cm.group(1))
                    clbl = c_ident(cm.group(3))
                    stmts.append(f"        case {cval}: {{ {emit_phi_and_goto(blk_lbl, clbl, '')} }}")
                stmts.append(f"        default: {{ {emit_phi_and_goto(blk_lbl, def_lbl, '')} }}")
                stmts.append("    }")
                continue

            if line == "unreachable":
                stmts.append("    for (;;) {}")
                continue

            # Void call: [tail] call [fastcc] void @fn(args)
            m_vcall = re.match(
                r"^(?:tail\s+|musttail\s+)?call\s+(?:[a-z0-9_]+\s+)*void\s+@([A-Za-z0-9_$.]+)\s*\((.*)\)",
                line,
            )
            if m_vcall:
                callee = m_vcall.group(1)
                args_str = m_vcall.group(2)
                # Trim trailing attrs after matching closing paren
                c_paren = line.index("@" + callee)
                p0 = line.index("(", c_paren)
                d = 0
                p1 = p0
                for j in range(p0, len(line)):
                    if line[j] == "(":
                        d += 1
                    elif line[j] == ")":
                        d -= 1
                        if d == 0:
                            p1 = j
                            break
                args_str = line[p0 + 1 : p1].strip()
                if callee.startswith("llvm.lifetime.") or callee.startswith("llvm.assume") or callee.startswith("llvm.experimental.noalias."):
                    continue
                parsed_args = [parse_call_arg(a) for a in split_top_level(args_str)] if args_str else []
                if callee.startswith("llvm.memset."):
                    dst_p, fill_v, nbytes = parsed_args[0][1], parsed_args[1][1], parsed_args[2][1]
                    stmts.append(
                        f"    {{ uint8_t *_mp = (uint8_t *)({dst_p}); uint32_t _mi; "
                        f"for (_mi = 0; _mi < (uint32_t)({nbytes}); _mi++) _mp[_mi] = (uint8_t)({fill_v}); }}"
                    )
                    continue
                if callee.startswith("llvm.memcpy."):
                    dst_p, src_p, nbytes = parsed_args[0][1], parsed_args[1][1], parsed_args[2][1]
                    stmts.append(
                        f"    {{ uint8_t *_dp = (uint8_t *)({dst_p}); const uint8_t *_sp = (const uint8_t *)({src_p}); "
                        f"uint32_t _mi; for (_mi = 0; _mi < (uint32_t)({nbytes}); _mi++) _dp[_mi] = _sp[_mi]; }}"
                    )
                    continue
                arg_list = ", ".join(a[1] for a in parsed_args)
                stmts.append(f"    {c_ident(callee)}({arg_list});")
                continue

            # Assignment: %dst = <rhs>
            m_ass = re.match(r"^(%[A-Za-z0-9_.$-]+)\s*=\s*(.+)$", line)
            if m_ass:
                dst = c_ident(m_ass.group(1))
                rhs = m_ass.group(2).strip()

                # alloca <ty>[, align N]
                m_alloca = re.match(r"^alloca\s+(.+?)(?:,\s*align\s+(\d+))?$", rhs)
                if m_alloca:
                    sz = llvm_type_size(m_alloca.group(1))
                    al = int(m_alloca.group(2)) if m_alloca.group(2) else 4
                    buf_name = f"_alloca_{dst}"
                    if buf_name not in declared:
                        declared.add(buf_name)
                        decls.append(f"    uint8_t {buf_name}[{sz}] __attribute__((aligned({al})));")
                    declare(dst, "ptr")
                    stmts.append(f"    {dst} = (uintptr_t){buf_name};")
                    continue

                # getelementptr [inbounds] [nuw|nusw] <ty>, ptr <base>, <ity> <idx>...
                m_gep = re.match(
                    r"^getelementptr(?:\s+(?:inbounds|nuw|nusw))*\s+(.+)$",
                    rhs,
                )
                if m_gep:
                    gargs = split_top_level(m_gep.group(1))
                    elem_sz = llvm_type_size(gargs[0])
                    _, base_val = gargs[1].split(None, 1)
                    off_expr = parse_operand(base_val, "ptr")
                    for idx_arg in gargs[2:]:
                        ity, ival = idx_arg.split(None, 1)
                        idx_c = parse_operand(ival, ity)
                        if elem_sz == 1:
                            off_expr = f"(uintptr_t)(({off_expr}) + (uintptr_t)({c_signed(ity)})({idx_c}))"
                        else:
                            off_expr = f"(uintptr_t)(({off_expr}) + (uintptr_t)((int32_t)({c_signed(ity)})({idx_c}) * {elem_sz}))"
                    declare(dst, "ptr")
                    stmts.append(f"    {dst} = {off_expr};")
                    continue

                # Value-returning call: [tail] call [attrs] <ty> @fn(args)
                m_rcall = re.match(
                    r"^(?:tail\s+|musttail\s+)?call\s+(?:(?:noundef|signext|zeroext|fastcc|range\([^)]*\))\s+)*(i\d+|ptr)\s+@([A-Za-z0-9_$.]+)\s*\(",
                    rhs,
                )
                if m_rcall:
                    rty = m_rcall.group(1)
                    callee = m_rcall.group(2)
                    p0 = rhs.index("(", rhs.index("@" + callee))
                    d = 0
                    p1 = p0
                    for j in range(p0, len(rhs)):
                        if rhs[j] == "(":
                            d += 1
                        elif rhs[j] == ")":
                            d -= 1
                            if d == 0:
                                p1 = j
                                break
                    args_str = rhs[p0 + 1 : p1].strip()
                    parsed_args = [parse_call_arg(a) for a in split_top_level(args_str)] if args_str else []
                    declare(dst, rty)
                    ct, st = c_type(rty), c_signed(rty) if rty != "ptr" else "int32_t"
                    if callee.startswith("llvm.smin."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})((({st})({a}) < ({st})({b})) ? ({st})({a}) : ({st})({b}));")
                        continue
                    if callee.startswith("llvm.smax."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})((({st})({a}) > ({st})({b})) ? ({st})({a}) : ({st})({b}));")
                        continue
                    if callee.startswith("llvm.umin."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})((({ct})({a}) < ({ct})({b})) ? ({ct})({a}) : ({ct})({b}));")
                        continue
                    if callee.startswith("llvm.umax."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})((({ct})({a}) > ({ct})({b})) ? ({ct})({a}) : ({ct})({b}));")
                        continue
                    if callee.startswith("llvm.usub.sat."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})((({ct})({a}) > ({ct})({b})) ? (({ct})({a}) - ({ct})({b})) : 0);")
                        continue
                    if callee.startswith("llvm.uadd.sat."):
                        a, b = parsed_args[0][1], parsed_args[1][1]
                        stmts.append(f"    {dst} = ({ct})(((({ct})({a}) + ({ct})({b})) < ({ct})({a})) ? ({ct})(~({ct})0) : (({ct})({a}) + ({ct})({b})));")
                        continue
                    if callee.startswith("llvm.abs."):
                        a = parsed_args[0][1]
                        stmts.append(f"    {dst} = ({ct})((({st})({a}) < 0) ? -({st})({a}) : ({st})({a}));")
                        continue
                    arg_list = ", ".join(a[1] for a in parsed_args)
                    stmts.append(f"    {dst} = {c_ident(callee)}({arg_list});")
                    continue

                # load [volatile] <ty>, ptr <ptr>[, align N]
                m_ld = re.match(
                    r"^load\s+(volatile\s+)?(i\d+|ptr),\s*ptr\s+(.+?)(?:,\s*align\s+\d+)?(?:\s*,.*)?$",
                    rhs,
                )
                if m_ld:
                    vol = "volatile " if m_ld.group(1) else ""
                    lty, lptr = m_ld.group(2), m_ld.group(3)
                    ct = c_type(lty)
                    declare(dst, lty)
                    stmts.append(f"    {dst} = *({vol}{ct} *)({parse_operand(lptr, 'ptr')});")
                    continue

                # Binary ops
                m_bin = re.match(
                    r"^(add|sub|mul|udiv|sdiv|urem|srem|and|or|xor|shl|lshr|ashr)"
                    r"(?:\s+(?:nuw|nsw|exact|disjoint))*\s+(i\d+)\s+([^,]+),\s*(.+)$",
                    rhs,
                )
                if m_bin:
                    op, bty, lhs, r_op = m_bin.group(1), m_bin.group(2), m_bin.group(3), m_bin.group(4)
                    declare(dst, bty)
                    a = parse_operand(lhs, bty)
                    b = parse_operand(r_op, bty)
                    ct = c_type(bty)
                    st = c_signed(bty)
                    ops = {
                        "add": f"({ct})(({ct})({a}) + ({ct})({b}))",
                        "sub": f"({ct})(({ct})({a}) - ({ct})({b}))",
                        "mul": f"({ct})(({ct})({a}) * ({ct})({b}))",
                        "udiv": f"({ct})(({ct})({a}) / ({ct})({b}))",
                        "sdiv": f"({ct})(({st})({a}) / ({st})({b}))",
                        "urem": f"({ct})(({ct})({a}) % ({ct})({b}))",
                        "srem": f"({ct})(({st})({a}) % ({st})({b}))",
                        "and": f"({ct})(({ct})({a}) & ({ct})({b}))",
                        "or": f"({ct})(({ct})({a}) | ({ct})({b}))",
                        "xor": f"({ct})(({ct})({a}) ^ ({ct})({b}))",
                        "shl": f"({ct})(({ct})({a}) << ({b}))",
                        "lshr": f"({ct})(({ct})({a}) >> ({b}))",
                        "ashr": f"({ct})(({st})({a}) >> ({b}))",
                    }
                    stmts.append(f"    {dst} = {ops[op]};")
                    continue

                # icmp
                m_cmp = re.match(
                    r"^icmp\s+(?:samesign\s+)?(eq|ne|ugt|uge|ult|ule|sgt|sge|slt|sle)\s+(i\d+|ptr)\s+([^,]+),\s*(.+)$",
                    rhs,
                )
                if m_cmp:
                    pred, cty, lhs, r_op = m_cmp.group(1), m_cmp.group(2), m_cmp.group(3), m_cmp.group(4)
                    declare(dst, "i1")
                    a = parse_operand(lhs, cty)
                    b = parse_operand(r_op, cty)
                    signed_preds = {"sgt": ">", "sge": ">=", "slt": "<", "sle": "<="}
                    unsigned_preds = {"eq": "==", "ne": "!=", "ugt": ">", "uge": ">=", "ult": "<", "ule": "<="}
                    if pred in signed_preds:
                        st = c_signed(cty)
                        stmts.append(f"    {dst} = (uint8_t)(({st})({a}) {signed_preds[pred]} ({st})({b}));")
                    else:
                        ut = c_type(cty)
                        stmts.append(f"    {dst} = (uint8_t)(({ut})({a}) {unsigned_preds[pred]} ({ut})({b}));")
                    continue

                # Casts
                m_cast = re.match(
                    r"^(zext|sext|trunc|bitcast|inttoptr|ptrtoint)\s+(?:nneg\s+)?(?:nuw\s+)?(?:nsw\s+)?(i\d+|ptr)\s+(.+?)\s+to\s+(i\d+|ptr)$",
                    rhs,
                )
                if m_cast:
                    cop, src_ty, sval, dst_ty = m_cast.groups()
                    declare(dst, dst_ty)
                    v = parse_operand(sval, src_ty)
                    if cop == "sext":
                        if src_ty == "i1":
                            stmts.append(f"    {dst} = ({c_type(dst_ty)})(({v}) ? -1 : 0);")
                        else:
                            stmts.append(f"    {dst} = ({c_type(dst_ty)})({c_signed(dst_ty)})({c_signed(src_ty)})({v});")
                    elif cop == "trunc" and dst_ty == "i1":
                        stmts.append(f"    {dst} = (uint8_t)(({v}) & 1u);")
                    else:
                        stmts.append(f"    {dst} = ({c_type(dst_ty)})({v});")
                    continue

                # select
                m_sel = re.match(
                    r"^select\s+i1\s+([^,]+),\s*(i\d+|ptr)\s+([^,]+),\s*(i\d+|ptr)\s+(.+)$",
                    rhs,
                )
                if m_sel:
                    cond, sty, tval, _, fval = m_sel.groups()
                    declare(dst, sty)
                    stmts.append(
                        f"    {dst} = ({parse_operand(cond, 'i1')}) ? ({parse_operand(tval, sty)}) : ({parse_operand(fval, sty)});"
                    )
                    continue

                # freeze
                m_frz = re.match(r"^freeze\s+(i\d+|ptr)\s+(.+)$", rhs)
                if m_frz:
                    fty, fval = m_frz.groups()
                    declare(dst, fty)
                    stmts.append(f"    {dst} = {parse_operand(fval, fty)};")
                    continue

            raise ValueError(f"Unsupported LLVM IR instruction in {fn_name}: {line}")

    out = [f"{sig} {{"]
    out.extend(decls)
    out.extend(stmts)
    out.append("}")
    return "\n".join(out)


def transpile(ll_text: str) -> str:
    lines = ll_text.splitlines()
    globals_c: List[str] = []
    fwd_decls: List[str] = []
    funcs: List[str] = []

    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if line.startswith("@"):
            globals_c.append(parse_global(line))
        elif line.startswith("define "):
            header = line
            body = []
            i += 1
            while i < len(lines) and lines[i].strip() != "}":
                body.append(lines[i])
                i += 1
            ret_ty, fn_name, params = parse_fn_signature(header)
            fwd_decls.append(format_fn_sig(ret_ty, fn_name, params) + ";")
            funcs.append(parse_define(header, body))
        i += 1

    header_c = [
        "/* Auto-generated from LLVM IR by llvm_ir_to_c.py */",
        "#include <stdint.h>",
        "",
    ]
    return "\n\n".join(header_c + globals_c + ["\n".join(fwd_decls)] + funcs) + "\n"


def main():
    if len(sys.argv) != 3:
        sys.exit(f"Usage: {sys.argv[0]} <input.ll> <output.c>")
    ll_path, c_path = Path(sys.argv[1]), Path(sys.argv[2])
    c_code = transpile(ll_path.read_text())
    c_path.write_text(c_code)


if __name__ == "__main__":
    main()
