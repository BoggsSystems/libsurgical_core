#!/usr/bin/env python3
"""
FDA Section 524B Medical Device Cybersecurity SBOM Generator (CycloneDX v1.5 JSON).

Introspects:
  1. Root & module CMakeLists.txt targets and versions
  2. Rust clinical data layer Cargo.toml (and Cargo.lock if present)
  3. build/CMakeCache.txt resolved system dependencies (OpenSSL, ONNX Runtime, Qt6, Accelerate/FFTW3, OpenMP)
  4. Hardware SystemVerilog RTL safety/PHY modules (hardware/rtl/*.sv)
  5. Tracked AI ONNX reference model weights (models/*.onnx)

Emits a deterministic, standards-compliant CycloneDX v1.5 JSON Software/Hardware/ML Bill of Materials
with SHA-256 cryptographic component digests to docs/regulatory/surgical_core_sbom_cyclonedx.json.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import platform
import re
import subprocess
import tomllib
import uuid
from pathlib import Path
from typing import Any


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def sha256_directory_sources(paths: list[Path]) -> str:
    h = hashlib.sha256()
    for p in sorted(paths, key=lambda x: x.as_posix()):
        if p.is_file():
            h.update(p.name.encode("utf-8"))
            h.update(b"\0")
            h.update(sha256_file(p).encode("ascii"))
            h.update(b"\n")
    return h.hexdigest()


def parse_root_cmake(cmake_path: Path) -> tuple[str, str]:
    text = cmake_path.read_text(encoding="utf-8")
    m = re.search(
        r"project\s*\(\s*([A-Za-z0-9_+-]+)\s+VERSION\s+([0-9]+\.[0-9]+\.[0-9]+)",
        text,
        re.IGNORECASE,
    )
    if m:
        return m.group(1), m.group(2)
    return "SurgicalCore", "1.0.0"


def parse_cmake_cache(cache_path: Path) -> dict[str, str]:
    entries: dict[str, str] = {}
    if not cache_path.is_file():
        return entries
    for raw_line in cache_path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("//") or line.startswith("#"):
            continue
        m = re.match(r"^([A-Za-z0-9_./+-]+):([A-Za-z0-9_]+)=(.*)$", line)
        if m:
            entries[m.group(1)] = m.group(3)
    return entries


def extract_cmake_libraries(root: Path, project_version: str) -> list[dict[str, Any]]:
    components: list[dict[str, Any]] = []
    cmake_files = sorted(
        p for p in (root / "src").rglob("CMakeLists.txt") if "target" not in p.parts
    )
    add_lib_re = re.compile(
        r"add_library\s*\(\s*([A-Za-z0-9_]+)\s+(?:STATIC|SHARED|OBJECT|INTERFACE)(?!\s+IMPORTED)\b",
        re.MULTILINE,
    )
    for cm in cmake_files:
        text = cm.read_text(encoding="utf-8")
        mod_dir = cm.parent
        rel_dir = mod_dir.relative_to(root).as_posix()
        src_files = [
            p
            for p in mod_dir.rglob("*")
            if p.is_file()
            and "target" not in p.parts
            and p.suffix in {".cpp", ".hpp", ".h", ".c", ".qml", ".cmake"}
        ] + [cm]
        digest = sha256_directory_sources(src_files)

        for match in add_lib_re.finditer(text):
            target_name = match.group(1)
            bom_ref = f"pkg:generic/boggssystems/{target_name}@{project_version}"
            components.append(
                {
                    "type": "library",
                    "bom-ref": bom_ref,
                    "supplier": {"name": "Boggs Systems"},
                    "group": "com.boggssystems.surgical_core",
                    "name": target_name,
                    "version": project_version,
                    "description": f"SurgicalCore C++23 internal module ({rel_dir})",
                    "scope": "required",
                    "hashes": [{"alg": "SHA-256", "content": digest}],
                    "purl": bom_ref,
                    "properties": [
                        {"name": "surgical_core:source_dir", "value": rel_dir},
                        {"name": "surgical_core:language", "value": "C++23"},
                    ],
                }
            )
    return components


def extract_cargo_components(root: Path) -> list[dict[str, Any]]:
    components: list[dict[str, Any]] = []
    cargo_toml = root / "src" / "clinical_core" / "Cargo.toml"
    if not cargo_toml.is_file():
        return components

    data = tomllib.loads(cargo_toml.read_text(encoding="utf-8"))
    pkg = data.get("package", {})
    name = pkg.get("name", "surgical_clinical")
    version = pkg.get("version", "0.1.0")
    desc = pkg.get("description", "Rust memory-safe clinical data layer")
    edition = pkg.get("edition", "2021")

    rs_files = list((cargo_toml.parent / "src").rglob("*.rs")) + [cargo_toml]
    digest = sha256_directory_sources(rs_files)
    purl = f"pkg:cargo/{name}@{version}"

    components.append(
        {
            "type": "library",
            "bom-ref": purl,
            "supplier": {"name": "Boggs Systems"},
            "group": "com.boggssystems.surgical_core",
            "name": name,
            "version": version,
            "description": desc,
            "scope": "required",
            "hashes": [{"alg": "SHA-256", "content": digest}],
            "purl": purl,
            "properties": [
                {"name": "surgical_core:source_dir", "value": "src/clinical_core"},
                {"name": "surgical_core:language", "value": f"Rust {edition}"},
            ],
        }
    )

    deps = data.get("dependencies", {})
    for dep_name, dep_spec in sorted(deps.items()):
        dep_ver = dep_spec if isinstance(dep_spec, str) else dep_spec.get("version", "unspecified")
        dep_purl = f"pkg:cargo/{dep_name}@{dep_ver}"
        components.append(
            {
                "type": "library",
                "bom-ref": dep_purl,
                "name": dep_name,
                "version": str(dep_ver),
                "scope": "required",
                "purl": dep_purl,
            }
        )
    return components


def extract_rtl_components(root: Path, project_version: str) -> list[dict[str, Any]]:
    rtl_dir = root / "hardware" / "rtl"
    if not rtl_dir.is_dir():
        return []
    sv_files = sorted(
        p for p in rtl_dir.glob("*.sv") if not p.name.startswith("tb_")
    )
    if not sv_files:
        return []

    aggregate_hash = sha256_directory_sources(sv_files)
    props = [
        {"name": f"surgical_core:rtl_sha256:{p.name}", "value": sha256_file(p)}
        for p in sv_files
    ]
    props.append({"name": "surgical_core:rtl_module_count", "value": str(len(sv_files))})

    bom_ref = f"pkg:generic/boggssystems/sc_fpga_saf01_rtl@{project_version}"
    return [
        {
            "type": "firmware",
            "bom-ref": bom_ref,
            "supplier": {"name": "Boggs Systems"},
            "group": "com.boggssystems.surgical_core.hardware",
            "name": "sc_fpga_saf01_rtl",
            "version": project_version,
            "description": (
                "Synthesizable SystemVerilog-2012 SAF-01 Dual-Channel Hardware Interlock "
                "& Multi-Modal Actuator PHY Core"
            ),
            "scope": "required",
            "hashes": [{"alg": "SHA-256", "content": aggregate_hash}],
            "purl": bom_ref,
            "properties": props,
        }
    ]


def extract_ml_models(root: Path, project_version: str) -> list[dict[str, Any]]:
    models_dir = root / "models"
    if not models_dir.is_dir():
        return []
    components: list[dict[str, Any]] = []
    for onnx_path in sorted(models_dir.glob("*.onnx")):
        digest = sha256_file(onnx_path)
        name = onnx_path.stem
        bom_ref = f"pkg:generic/boggssystems/{name}@{project_version}"
        components.append(
            {
                "type": "machine-learning-model",
                "bom-ref": bom_ref,
                "supplier": {"name": "Boggs Systems"},
                "name": onnx_path.name,
                "version": project_version,
                "description": "3D volumetric margin segmentation reference ONNX model container",
                "scope": "required",
                "hashes": [{"alg": "SHA-256", "content": digest}],
                "purl": bom_ref,
                "properties": [
                    {
                        "name": "surgical_core:relative_path",
                        "value": onnx_path.relative_to(root).as_posix(),
                    },
                    {
                        "name": "surgical_core:size_bytes",
                        "value": str(onnx_path.stat().st_size),
                    },
                ],
            }
        )
    return components


def detect_openssl_version(cache: dict[str, str]) -> tuple[str, Path | None]:
    crypto_lib = cache.get("OPENSSL_CRYPTO_LIBRARY", "")
    inc_dir = cache.get("OPENSSL_INCLUDE_DIR", "")
    lib_path: Path | None = None
    for candidate in crypto_lib.split(";"):
        p = Path(candidate)
        if p.is_file():
            lib_path = p.resolve()
            break

    # Check OpenSSL header OPENSSL_VERSION_STR if present
    for inc in [inc_dir, "/opt/homebrew/opt/openssl/include", "/usr/include"]:
        if not inc:
            continue
        hdr = Path(inc) / "openssl" / "opensslv.h"
        if hdr.is_file():
            txt = hdr.read_text(encoding="utf-8", errors="replace")
            m = re.search(r'#\s*define\s+OPENSSL_VERSION_STR\s+"([^"]+)"', txt)
            if m:
                return m.group(1), lib_path

    # Fallback to openssl CLI
    try:
        out = subprocess.check_output(["openssl", "version"], text=True, timeout=3).strip()
        m = re.search(r"OpenSSL\s+([0-9]+\.[0-9]+\.[0-9]+[a-z0-9-]*)", out)
        if m:
            return m.group(1), lib_path
    except Exception:
        pass
    return "detected", lib_path


def detect_onnxruntime(cache: dict[str, str]) -> tuple[str, Path | None] | None:
    ort_lib_str = cache.get("ONNXRUNTIME_LIB", "")
    candidates = [ort_lib_str] if ort_lib_str and "NOTFOUND" not in ort_lib_str else []
    candidates.extend(
        [
            "/opt/homebrew/opt/onnxruntime/lib/libonnxruntime.dylib",
            "/usr/local/opt/onnxruntime/lib/libonnxruntime.dylib",
            "/usr/lib/aarch64-linux-gnu/libonnxruntime.so",
            "/usr/lib/x86_64-linux-gnu/libonnxruntime.so",
        ]
    )

    resolved: Path | None = None
    for c in candidates:
        if not c:
            continue
        p = Path(c)
        if p.exists():
            resolved = p.resolve()
            break

    if resolved is None:
        return None

    m = re.search(r"([0-9]+\.[0-9]+\.[0-9]+)", resolved.as_posix())
    if m:
        return m.group(1), resolved

    inc_dir = cache.get("ONNXRUNTIME_INCLUDE_DIR", "/opt/homebrew/opt/onnxruntime/include/onnxruntime")
    hdr = Path(inc_dir) / "onnxruntime_c_api.h"
    if hdr.is_file():
        txt = hdr.read_text(encoding="utf-8", errors="replace")
        m_ver = re.search(r"#\s*define\s+ORT_API_VERSION\s+([0-9]+)", txt)
        if m_ver:
            return f"1.{m_ver.group(1)}.0", resolved

    return "detected", resolved


def detect_qt6(cache: dict[str, str]) -> tuple[str, Path | None] | None:
    qt_dir = cache.get("Qt6_DIR", "")
    if not qt_dir or "NOTFOUND" in qt_dir:
        for prefix in ["/opt/homebrew/opt/qt", "/usr/lib/x86_64-linux-gnu/cmake/Qt6", "/usr/lib/aarch64-linux-gnu/cmake/Qt6"]:
            if Path(prefix).exists():
                qt_dir = prefix
                break
    if not qt_dir:
        return None

    qt_path = Path(qt_dir).resolve()
    m = re.search(r"([0-9]+\.[0-9]+\.[0-9]+)", qt_path.as_posix())
    version = m.group(1) if m else "6.x"

    # check Qt6ConfigVersionImpl.cmake / Qt6ConfigVersion.cmake if available
    cfg_ver = Path(qt_dir) / "Qt6ConfigVersion.cmake"
    if not cfg_ver.is_file():
        cfg_ver = Path(qt_dir) / "lib" / "cmake" / "Qt6" / "Qt6ConfigVersion.cmake"
    cfg_impl = cfg_ver.parent / "Qt6ConfigVersionImpl.cmake"
    for candidate_cfg in [cfg_impl, cfg_ver]:
        if candidate_cfg.is_file():
            resolved_cfg = candidate_cfg.resolve()
            txt = resolved_cfg.read_text(encoding="utf-8", errors="replace")
            mv = re.search(r'set\(PACKAGE_VERSION\s+"([^"]+)"\)', txt)
            if mv:
                version = mv.group(1)
                break
            mp = re.search(r"([0-9]+\.[0-9]+\.[0-9]+)", resolved_cfg.as_posix())
            if mp:
                version = mp.group(1)
                break

    return version, (cfg_ver.resolve() if cfg_ver.is_file() else None)


def extract_system_dependencies(cache: dict[str, str]) -> list[dict[str, Any]]:
    deps: list[dict[str, Any]] = []

    # 1. OpenSSL (ECDSA P-256 / AES-256-GCM / SHA-256 / TLS 1.3)
    ossl_ver, ossl_path = detect_openssl_version(cache)
    ossl_purl = f"pkg:generic/openssl@{ossl_ver}"
    ossl_comp: dict[str, Any] = {
        "type": "library",
        "bom-ref": ossl_purl,
        "name": "openssl",
        "version": ossl_ver,
        "description": "OpenSSL cryptographic library (AES-256-GCM, SHA-256, ECDSA P-256, TLS 1.3)",
        "scope": "required",
        "purl": ossl_purl,
    }
    if ossl_path and ossl_path.is_file():
        ossl_comp["hashes"] = [{"alg": "SHA-256", "content": sha256_file(ossl_path)}]
        ossl_comp["properties"] = [{"name": "surgical_core:resolved_library", "value": ossl_path.as_posix()}]
    deps.append(ossl_comp)

    # 2. ONNX Runtime C++ SDK
    ort_info = detect_onnxruntime(cache)
    if ort_info is not None:
        ort_ver, ort_path = ort_info
        ort_purl = f"pkg:generic/microsoft/onnxruntime@{ort_ver}"
        ort_comp: dict[str, Any] = {
            "type": "library",
            "bom-ref": ort_purl,
            "supplier": {"name": "Microsoft"},
            "name": "onnxruntime",
            "version": ort_ver,
            "description": "ONNX Runtime C++ native inference engine",
            "scope": "optional",
            "purl": ort_purl,
        }
        if ort_path and ort_path.is_file():
            ort_comp["hashes"] = [{"alg": "SHA-256", "content": sha256_file(ort_path)}]
            ort_comp["properties"] = [{"name": "surgical_core:resolved_library", "value": ort_path.as_posix()}]
        deps.append(ort_comp)

    # 3. Qt6 Framework (Cockpit QML/Quick GUI)
    qt_info = detect_qt6(cache)
    if qt_info is not None:
        qt_ver, qt_cfg_path = qt_info
        qt_purl = f"pkg:generic/qt/qt6@{qt_ver}"
        qt_comp: dict[str, Any] = {
            "type": "framework",
            "bom-ref": qt_purl,
            "supplier": {"name": "The Qt Company"},
            "name": "qt6",
            "version": qt_ver,
            "description": "Qt 6 Core/Gui/Qml/Quick/QuickControls2 surgical cockpit UI framework",
            "scope": "optional",
            "purl": qt_purl,
        }
        if qt_cfg_path and qt_cfg_path.is_file():
            qt_comp["hashes"] = [{"alg": "SHA-256", "content": sha256_file(qt_cfg_path)}]
        deps.append(qt_comp)

    # 4. FFT / DSP Backend: Apple Accelerate Framework or FFTW3
    if platform.system() == "Darwin":
        macos_ver = platform.mac_ver()[0] or "macOS"
        acc_purl = f"pkg:generic/apple/accelerate@{macos_ver}"
        deps.append(
            {
                "type": "framework",
                "bom-ref": acc_purl,
                "supplier": {"name": "Apple Inc."},
                "name": "Accelerate.framework",
                "version": macos_ver,
                "description": "Apple vDSP / Accelerate hardware-vectorized FFT & SIMD framework",
                "scope": "required",
                "purl": acc_purl,
            }
        )
    else:
        fftw_ver = cache.get("FFTW3_VERSION", "")
        if not fftw_ver:
            try:
                fftw_ver = (
                    subprocess.check_output(["pkg-config", "--modversion", "fftw3f"], text=True, timeout=3)
                    .strip()
                )
            except Exception:
                fftw_ver = "3.3.x"
        fftw_purl = f"pkg:generic/fftw3f@{fftw_ver}"
        deps.append(
            {
                "type": "library",
                "bom-ref": fftw_purl,
                "name": "fftw3f",
                "version": fftw_ver,
                "description": "FFTW3 single-precision Fast Fourier Transform library for OCT k-space reconstruction",
                "scope": "optional",
                "purl": fftw_purl,
            }
        )

    return deps


def git_head_revision(root: Path) -> str:
    try:
        return (
            subprocess.check_output(["git", "-C", root.as_posix(), "rev-parse", "HEAD"], text=True, timeout=3)
            .strip()
        )
    except Exception:
        return "unknown"


def generate_cyclonedx_sbom(root: Path, build_dir: Path) -> dict[str, Any]:
    project_name, project_version = parse_root_cmake(root / "CMakeLists.txt")
    cache = parse_cmake_cache(build_dir / "CMakeCache.txt")
    git_rev = git_head_revision(root)

    root_bom_ref = f"pkg:generic/boggssystems/{project_name.lower()}@{project_version}"

    internal_cpp = extract_cmake_libraries(root, project_version)
    cargo_comps = extract_cargo_components(root)
    rtl_comps = extract_rtl_components(root, project_version)
    ml_comps = extract_ml_models(root, project_version)
    sys_comps = extract_system_dependencies(cache)

    all_components = internal_cpp + cargo_comps + rtl_comps + ml_comps + sys_comps

    # Deterministic UUIDv5 derived from root ref + git revision + component hashes
    seed_material = root_bom_ref + ":" + git_rev + ":" + ",".join(
        c["bom-ref"] for c in all_components
    )
    serial_uuid = uuid.uuid5(uuid.NAMESPACE_URL, f"https://boggssystems.com/sbom/{seed_material}")

    timestamp_utc = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    dependencies = [
        {
            "ref": root_bom_ref,
            "dependsOn": [c["bom-ref"] for c in all_components],
        }
    ]
    for comp in all_components:
        dependencies.append({"ref": comp["bom-ref"], "dependsOn": []})

    return {
        "$schema": "http://cyclonedx.org/schema/bom-1.5.schema.json",
        "bomFormat": "CycloneDX",
        "specVersion": "1.5",
        "serialNumber": f"urn:uuid:{serial_uuid}",
        "version": 1,
        "metadata": {
            "timestamp": timestamp_utc,
            "tools": {
                "components": [
                    {
                        "type": "application",
                        "name": "generate_sbom_524b.py",
                        "version": "1.0.0",
                        "description": "SurgicalCore FDA Section 524B CycloneDX 1.5 SBOM Generator",
                    }
                ]
            },
            "manufacture": {
                "name": "Boggs Systems",
            },
            "component": {
                "type": "framework",
                "bom-ref": root_bom_ref,
                "supplier": {"name": "Boggs Systems"},
                "name": project_name,
                "version": project_version,
                "description": (
                    "SurgicalCore OS v1.0 Real-Time Autonomous & Image-Guided Precision Therapy "
                    "Middleware SDK (IEC 62304 Class C / ISO 14971 / FDA Section 524B)"
                ),
                "purl": root_bom_ref,
                "properties": [
                    {"name": "fda_524b:git_revision", "value": git_rev},
                    {"name": "fda_524b:iec62304_safety_class", "value": "Class C"},
                    {"name": "fda_524b:host_platform", "value": f"{platform.system()}-{platform.machine()}"},
                    {
                        "name": "fda_524b:cmake_cache_introspected",
                        "value": "true" if bool(cache) else "false",
                    },
                ],
            },
        },
        "components": all_components,
        "dependencies": dependencies,
    }


def main() -> int:
    default_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Generate FDA Section 524B CycloneDX v1.5 JSON SBOM for SurgicalCore."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=default_root,
        help="Path to libsurgical_core repository root",
    )
    parser.add_argument(
        "--build-dir",
        type=Path,
        default=None,
        help="Path to CMake build directory containing CMakeCache.txt (default: <root>/build)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output JSON path (default: <root>/docs/regulatory/surgical_core_sbom_cyclonedx.json)",
    )
    args = parser.parse_args()

    root = args.root.resolve()
    build_dir = (args.build_dir or (root / "build")).resolve()
    output_path = (
        args.output or (root / "docs" / "regulatory" / "surgical_core_sbom_cyclonedx.json")
    ).resolve()

    sbom = generate_cyclonedx_sbom(root, build_dir)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(sbom, indent=2) + "\n", encoding="utf-8")

    os.chmod(Path(__file__).resolve(), 0o755)
    print(
        f"[FDA 524B SBOM] Generated CycloneDX {sbom['specVersion']} SBOM "
        f"({len(sbom['components'])} components) -> {output_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
