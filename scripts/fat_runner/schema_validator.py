"""Pure-Python strict JSON Schema validator for SC-200 Stage-8A FAT-27 attestation."""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any, Dict, List


DEFAULT_SCHEMA_PATH = Path(__file__).resolve().parent / "schemas" / "sc200_fat_attestation_schema.json"


class SchemaValidationError(ValueError):
    """Raised when an attestation payload fails strict Stage-8A schema validation."""

    def __init__(self, errors: List[str]) -> None:
        self.errors = errors
        super().__init__("; ".join(errors))


def _is_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _is_number(val: Any) -> bool:
    return (isinstance(val, (int, float)) and not isinstance(val, bool))


def _resolve_ref(ref: str, root_schema: Dict[str, Any]) -> Dict[str, Any]:
    if not ref.startswith("#/"):
        raise ValueError(f"Unsupported $ref: {ref}")
    cur: Any = root_schema
    for part in ref[2:].split("/"):
        cur = cur[part]
    return cur


def _validate_node(
    value: Any,
    schema: Dict[str, Any],
    root_schema: Dict[str, Any],
    path: str,
    errors: List[str],
) -> None:
    if "$ref" in schema:
        schema = _resolve_ref(schema["$ref"], root_schema)

    if "const" in schema:
        expected = schema["const"]
        if isinstance(expected, float) and _is_number(value):
            if float(value) != expected:
                errors.append(f"{path}: expected const {expected}, got {value}")
        elif value != expected or type(value) is not type(expected):
            # Allow int/float equivalence only when expected is float
            errors.append(f"{path}: expected const {expected!r}, got {value!r}")

    if "enum" in schema:
        if value not in schema["enum"] or isinstance(value, bool) and not any(isinstance(e, bool) for e in schema["enum"]):
            errors.append(f"{path}: value {value!r} not in enum {schema['enum']!r}")

    expected_type = schema.get("type")
    if expected_type == "object":
        if not isinstance(value, dict):
            errors.append(f"{path}: expected object, got {type(value).__name__}")
            return
        for req in schema.get("required", []):
            if req not in value:
                errors.append(f"{path}: missing required field '{req}'")
        if "minProperties" in schema and len(value) < schema["minProperties"]:
            errors.append(f"{path}: expected at least {schema['minProperties']} properties")
        props = schema.get("properties", {})
        add_props = schema.get("additionalProperties", True)
        for k, v in value.items():
            sub_path = f"{path}.{k}"
            if k in props:
                _validate_node(v, props[k], root_schema, sub_path, errors)
            elif add_props is False:
                errors.append(f"{path}: unexpected additional property '{k}'")
            elif isinstance(add_props, dict):
                _validate_node(v, add_props, root_schema, sub_path, errors)

    elif expected_type == "array":
        if not isinstance(value, list):
            errors.append(f"{path}: expected array, got {type(value).__name__}")
            return
        if "minItems" in schema and len(value) < schema["minItems"]:
            errors.append(f"{path}: expected at least {schema['minItems']} items")
        item_schema = schema.get("items")
        if item_schema:
            for idx, item in enumerate(value):
                _validate_node(item, item_schema, root_schema, f"{path}[{idx}]", errors)

    elif expected_type == "string":
        if not isinstance(value, str):
            errors.append(f"{path}: expected string, got {type(value).__name__}")
            return
        if "minLength" in schema and len(value) < schema["minLength"]:
            errors.append(f"{path}: string length < {schema['minLength']}")
        if "pattern" in schema and not re.match(schema["pattern"], value):
            errors.append(f"{path}: string '{value}' does not match pattern {schema['pattern']}")

    elif expected_type == "integer":
        if not _is_int(value):
            errors.append(f"{path}: expected integer, got {type(value).__name__}")
            return
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{path}: value {value} < minimum {schema['minimum']}")
        if "maximum" in schema and value > schema["maximum"]:
            errors.append(f"{path}: value {value} > maximum {schema['maximum']}")

    elif expected_type == "number":
        if not _is_number(value):
            errors.append(f"{path}: expected number, got {type(value).__name__}")
            return
        if "minimum" in schema and float(value) < float(schema["minimum"]):
            errors.append(f"{path}: value {value} < minimum {schema['minimum']}")
        if "maximum" in schema and float(value) > float(schema["maximum"]):
            errors.append(f"{path}: value {value} > maximum {schema['maximum']}")

    elif expected_type == "boolean":
        if not isinstance(value, bool):
            errors.append(f"{path}: expected boolean, got {type(value).__name__}")
            return


def validate_fat_attestation(
    payload: Dict[str, Any],
    schema_path: Path = DEFAULT_SCHEMA_PATH,
) -> None:
    """Validates a Stage-8A FAT attestation dict against the strict SC-200 REV 2.2 schema."""
    with schema_path.open("r", encoding="utf-8") as fh:
        schema = json.load(fh)

    errors: List[str] = []
    _validate_node(payload, schema, schema, "$", errors)

    # Cross-field Stage-8A semantic checks
    if isinstance(payload, dict):
        fat = payload.get("fat_measurements", {})
        if isinstance(fat, dict):
            total_checks = 0
            passed_checks = 0
            for idx in range(1, 9):
                key = f"FAT_0{idx}"
                suite = fat.get(key, {})
                if isinstance(suite, dict):
                    if suite.get("suite_id") != key:
                        errors.append(f"$.fat_measurements.{key}.suite_id: expected '{key}'")
                    checks = suite.get("checks", [])
                    if isinstance(checks, list):
                        if suite.get("checks_total") != len(checks):
                            errors.append(
                                f"$.fat_measurements.{key}.checks_total: mismatch with checks array length"
                            )
                        actual_passed = sum(1 for c in checks if isinstance(c, dict) and c.get("passed") is True)
                        if suite.get("checks_passed") != actual_passed:
                            errors.append(
                                f"$.fat_measurements.{key}.checks_passed: mismatch with checks array"
                            )
                        total_checks += len(checks)
                        passed_checks += actual_passed
            if total_checks != 27 or passed_checks != 27:
                errors.append(
                    f"$.fat_measurements: sum of FAT_01..FAT_08 checks must be 27/27 (got {passed_checks}/{total_checks})"
                )

    if errors:
        raise SchemaValidationError(errors)
