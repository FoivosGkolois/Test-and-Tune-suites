from __future__ import annotations
from dataclasses import dataclass

@dataclass(slots=True)
class ParsedLine:
    tag: str
    values: dict[str, object]
    raw: str

def _coerce(text: str) -> object:
    value = text.strip()
    if not value:
        return ""
    lower = value.lower()
    if lower in {"nan", "+nan", "-nan"}:
        return float("nan")
    try:
        if all(ch not in lower for ch in (".", "e")):
            return int(value)
        return float(value)
    except ValueError:
        return value

def parse_line(raw: str) -> ParsedLine | None:
    line = raw.strip()
    if not line:
        return None
    parts = [part.strip() for part in line.split(",")]
    values: dict[str, object] = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        values[key.strip()] = _coerce(value)
    return ParsedLine(parts[0], values, line)

def build_command(command_id: int, name: str, **values: object) -> str:
    fields = ["CMD", f"id={int(command_id)}", f"name={name}"]
    for key, value in values.items():
        if isinstance(value, bool):
            value = 1 if value else 0
        fields.append(f"{key}={value}")
    return ",".join(fields)
