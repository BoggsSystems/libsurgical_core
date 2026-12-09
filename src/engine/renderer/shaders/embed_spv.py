#!/usr/bin/env python3
"""Convert a compiled SPIR-V binary (.spv) into a C++20 uint32_t[] header."""

import pathlib
import struct
import sys


def main() -> int:
    if len(sys.argv) != 4:
        sys.stderr.write("Usage: embed_spv.py <input.spv> <output.hpp> <symbol_name>\n")
        return 1

    spv_path = pathlib.Path(sys.argv[1])
    out_path = pathlib.Path(sys.argv[2])
    symbol = sys.argv[3]

    data = spv_path.read_bytes()
    if len(data) < 4 or (len(data) % 4) != 0:
        raise ValueError(f"Invalid SPIR-V byte length {len(data)} in {spv_path}")

    words = struct.unpack(f"<{len(data) // 4}I", data)
    if words[0] != 0x07230203:
        raise ValueError(f"Invalid SPIR-V magic 0x{words[0]:08x} in {spv_path}")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "#pragma once",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        "namespace SurgicalCore::Renderer::Shaders {",
        "",
        f"inline constexpr uint32_t {symbol}[] = {{",
    ]
    for i in range(0, len(words), 8):
        chunk = ", ".join(f"0x{w:08x}u" for w in words[i : i + 8])
        lines.append(f"    {chunk},")
    lines.extend([
        "};",
        f"inline constexpr size_t {symbol}WordCount = {len(words)}u;",
        f"inline constexpr size_t {symbol}ByteSize = {len(data)}u;",
        "",
        "} // namespace SurgicalCore::Renderer::Shaders",
        "",
    ])
    out_path.write_text("\n".join(lines), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
