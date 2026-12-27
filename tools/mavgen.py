#!/usr/bin/env python3
"""
mavgen.py - minimal MAVLink code generator for telemetry-engine.

Reads the official MAVLink XML dialect files and generates:

  include/te/mavlink/generated/msg_table.inc   CRC_EXTRA / length / name table for *every*
                                               message in the dialect tree (used by the
                                               frame parser to validate checksums).
  include/te/mavlink/generated/messages.hpp    Typed structs + encode()/decode() for the
                                               subset of messages the engine understands.
  include/te/mavlink/generated/enums.hpp       Selected MAVLink enums.
  tests/generated/xval_cases.inc               Cross-validation test bodies that compare this
                                               implementation against the reference C library.

Why generate instead of hand-writing?  The wire layout of a MAVLink message is *derived*
(fields are re-ordered by size, CRC_EXTRA is a hash of the field list), so hand-written
structs silently rot.  Generating them from the XML keeps layout, lengths and CRC seeds
correct by construction.

Usage:  python3 tools/mavgen.py            (run from the repository root)
"""
from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XML_DIR = os.path.join(ROOT, "third_party", "mavlink-xml")
TOP_DIALECT = "ardupilotmega.xml"

# Messages for which typed structs / encode / decode are generated.
TYPED_MESSAGES = [
    "HEARTBEAT", "SYS_STATUS", "SYSTEM_TIME", "PING", "SET_MODE",
    "PARAM_REQUEST_READ", "PARAM_REQUEST_LIST", "PARAM_VALUE", "PARAM_SET",
    "GPS_RAW_INT", "ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT",
    "MISSION_REQUEST", "MISSION_CURRENT", "MISSION_REQUEST_LIST", "MISSION_COUNT",
    "MISSION_CLEAR_ALL", "MISSION_ITEM_REACHED", "MISSION_ACK", "MISSION_REQUEST_INT",
    "NAV_CONTROLLER_OUTPUT", "RC_CHANNELS", "REQUEST_DATA_STREAM", "MISSION_ITEM_INT",
    "VFR_HUD", "COMMAND_INT", "COMMAND_LONG", "COMMAND_ACK",
    "SET_POSITION_TARGET_GLOBAL_INT", "POSITION_TARGET_GLOBAL_INT",
    "RADIO_STATUS", "TIMESYNC", "BATTERY_STATUS", "AUTOPILOT_VERSION",
    "WIND", "EKF_STATUS_REPORT", "VIBRATION", "HOME_POSITION",
    "MESSAGE_INTERVAL", "EXTENDED_SYS_STATE", "STATUSTEXT",
]

# Enums copied verbatim into enums.hpp.
ENUMS = [
    "MAV_AUTOPILOT", "MAV_TYPE", "MAV_MODE_FLAG", "MAV_STATE", "MAV_COMPONENT",
    "MAV_FRAME", "MAV_CMD", "MAV_RESULT", "MAV_MISSION_RESULT", "MAV_MISSION_TYPE",
    "MAV_SEVERITY", "GPS_FIX_TYPE", "MAV_LANDED_STATE", "MAV_VTOL_STATE",
    "MAV_SYS_STATUS_SENSOR", "POSITION_TARGET_TYPEMASK", "MAV_DATA_STREAM",
    "COPTER_MODE", "PLANE_MODE", "MAV_PARAM_TYPE", "MAV_BATTERY_FUNCTION", "MAV_BATTERY_TYPE",
]

TYPE_SIZE = {
    "float": 4, "double": 8, "char": 1,
    "int8_t": 1, "uint8_t": 1, "uint8_t_mavlink_version": 1,
    "int16_t": 2, "uint16_t": 2, "int32_t": 4, "uint32_t": 4,
    "int64_t": 8, "uint64_t": 8,
}

CPP_KEYWORDS = {"class", "new", "delete", "default", "switch", "case", "register", "union", "template"}


@dataclass
class Field:
    name: str
    base_type: str      # e.g. "uint8_t" ("uint8_t_mavlink_version" is normalised to "uint8_t")
    array_len: int      # 0 for scalars
    extension: bool
    offset: int = 0
    # Set for "uint8_t_mavlink_version" fields: the sender does not choose the value, it is the
    # protocol version declared by the dialect (<version>3</version>). The reference generator
    # hard-codes it in the encoder; here it is the default member initialiser.
    fixed_value: Optional[int] = None

    @property
    def size(self) -> int:
        return TYPE_SIZE[self.base_type]

    @property
    def wire_len(self) -> int:
        return self.size * (self.array_len or 1)

    @property
    def cpp_name(self) -> str:
        return self.name + "_" if self.name in CPP_KEYWORDS else self.name


@dataclass
class Message:
    msgid: int
    name: str
    fields: List[Field] = field(default_factory=list)   # in wire order
    xml_fields: List[Field] = field(default_factory=list)  # in XML order
    crc_extra: int = 0
    min_len: int = 0
    max_len: int = 0

    @property
    def cpp_name(self) -> str:
        return "".join(p.capitalize() for p in self.name.split("_"))


@dataclass
class EnumEntry:
    name: str
    value: int


@dataclass
class Enum:
    name: str
    entries: List[EnumEntry] = field(default_factory=list)


class X25:
    """CRC-16/MCRF4XX as used by MAVLink."""

    def __init__(self) -> None:
        self.crc = 0xFFFF

    def accumulate(self, data: bytes) -> None:
        for b in data:
            tmp = b ^ (self.crc & 0xFF)
            tmp = (tmp ^ (tmp << 4)) & 0xFF
            self.crc = ((self.crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def crc_extra_of(msg: Message) -> int:
    crc = X25()
    crc.accumulate((msg.name + " ").encode())
    for f in msg.fields:
        if f.extension:
            continue
        crc.accumulate((f.base_type + " ").encode())
        crc.accumulate((f.name + " ").encode())
        if f.array_len:
            crc.accumulate(bytes([f.array_len]))
    return (crc.crc & 0xFF) ^ (crc.crc >> 8)


def parse_int(text: str) -> int:
    text = text.strip()
    if text.startswith("0x") or text.startswith("0X"):
        return int(text, 16)
    if text.startswith("0b"):
        return int(text, 2)
    if "**" in text:
        base, exp = text.split("**")
        return int(base) ** int(exp)
    return int(text)


def load_dialect(filename: str, messages: Dict[int, Message], enums: Dict[str, Enum], seen: set) -> None:
    if filename in seen:
        return
    seen.add(filename)
    tree = ET.parse(os.path.join(XML_DIR, filename))
    root = tree.getroot()
    for inc in root.findall("include"):
        load_dialect(inc.text.strip(), messages, enums, seen)
    version_node = root.find("version")
    protocol_version = int(version_node.text.strip()) if version_node is not None else 3

    for e in root.iter("enum"):
        name = e.get("name")
        enum = enums.setdefault(name, Enum(name))
        for entry in e.findall("entry"):
            if entry.get("value") is None:
                continue
            enum.entries.append(EnumEntry(entry.get("name"), parse_int(entry.get("value"))))

    for m in root.iter("message"):
        msg = Message(int(m.get("id")), m.get("name"))
        in_ext = False
        for child in m:
            if child.tag == "extensions":
                in_ext = True
                continue
            if child.tag != "field":
                continue
            t = child.get("type")
            array_len = 0
            if "[" in t:
                t, rest = t.split("[")
                array_len = int(rest.rstrip("]"))
            fixed = None
            if t == "uint8_t_mavlink_version":
                t = "uint8_t"
                fixed = protocol_version
            msg.xml_fields.append(Field(child.get("name"), t, array_len, in_ext, fixed_value=fixed))
        base = [f for f in msg.xml_fields if not f.extension]
        ext = [f for f in msg.xml_fields if f.extension]
        base.sort(key=lambda f: -f.size)        # stable: preserves XML order within a size class
        msg.fields = base + ext
        off = 0
        for f in msg.fields:
            f.offset = off
            off += f.wire_len
        msg.max_len = off
        msg.min_len = sum(f.wire_len for f in base)
        msg.crc_extra = crc_extra_of(msg)
        if msg.msgid in messages and messages[msg.msgid].name != msg.name:
            raise SystemExit(f"message id clash: {msg.msgid} {msg.name} vs {messages[msg.msgid].name}")
        messages[msg.msgid] = msg


HEADER = "// GENERATED by tools/mavgen.py from the official MAVLink XML definitions. DO NOT EDIT.\n"


def cpp_type(f: Field) -> str:
    return f.base_type


def gen_msg_table(messages: Dict[int, Message]) -> str:
    out = [HEADER, "// {msgid, crc_extra, min_len, max_len, name} sorted by msgid\n"]
    for mid in sorted(messages):
        m = messages[mid]
        out.append(f'{{{m.msgid}u, {m.crc_extra}, {m.min_len}, {m.max_len}, "{m.name}"}},\n')
    return "".join(out)


def gen_enums(enums: Dict[str, Enum]) -> str:
    out = [HEADER, "#pragma once\n#include <cstdint>\n\nnamespace te {\nnamespace mavlink {\n\n"]
    for name in ENUMS:
        e = enums.get(name)
        if e is None:
            raise SystemExit(f"enum {name} not found")
        out.append(f"enum {name} : std::uint32_t {{\n")
        seen = set()
        for entry in sorted(e.entries, key=lambda x: x.value):
            if entry.name in seen:
                continue
            seen.add(entry.name)
            out.append(f"    {entry.name} = {entry.value}u,\n")
        out.append("};\n\n")
    out.append("}  // namespace mavlink\n}  // namespace te\n")
    return "".join(out)


def gen_messages(messages_by_name: Dict[str, Message]) -> str:
    out = [HEADER, """#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "te/mavlink/frame.hpp"
#include "te/mavlink/wire.hpp"

namespace te {
namespace mavlink {

"""]
    for name in TYPED_MESSAGES:
        m = messages_by_name[name]
        cn = m.cpp_name
        out.append(f"/// {m.name} (#{m.msgid})\nstruct {cn} {{\n")
        out.append(f"    static constexpr std::uint32_t kId = {m.msgid}u;\n")
        out.append(f"    static constexpr std::uint8_t kCrcExtra = {m.crc_extra};\n")
        out.append(f"    static constexpr std::uint8_t kMinLen = {m.min_len};\n")
        out.append(f"    static constexpr std::uint8_t kLen = {m.max_len};\n")
        out.append(f'    static constexpr const char* kName = "{m.name}";\n\n')
        for f in m.fields:
            if f.array_len:
                out.append(f"    std::array<{cpp_type(f)}, {f.array_len}> {f.cpp_name}{{}};\n")
            else:
                init = "" if f.fixed_value is None else str(f.fixed_value)
                note = "" if f.fixed_value is None else "  ///< protocol version, filled in automatically"
                out.append(f"    {cpp_type(f)} {f.cpp_name}{{{init}}};{note}\n")
        for f in m.fields:
            if f.array_len and f.base_type == "char":
                out.append(f"\n    /// {f.name} as a std::string (stops at the first NUL).\n")
                out.append(f"    std::string {f.cpp_name}_str() const {{ return wire::to_string({f.cpp_name}.data(), {f.array_len}); }}\n")
                out.append(f"    void set_{f.cpp_name}(const std::string& s) {{ wire::from_string(s, {f.cpp_name}.data(), {f.array_len}); }}\n")
        out.append("};\n\n")

        # decode
        out.append(f"inline bool decode(const Frame& f, {cn}& m) noexcept {{\n")
        out.append(f"    if (f.msgid != {cn}::kId) return false;\n")
        out.append("    const wire::Reader r{f.payload(), f.len};\n")
        for f in m.fields:
            if f.array_len:
                out.append(f"    r.get_array({f.offset}, m.{f.cpp_name}.data(), {f.array_len});\n")
            else:
                out.append(f"    m.{f.cpp_name} = r.get<{cpp_type(f)}>({f.offset});\n")
        out.append("    return true;\n}\n\n")

        # encode
        out.append(f"/// Serialises as a MAVLink 2 frame into out (>= kMaxFrameLen bytes). Returns the frame length.\n")
        out.append(f"inline std::size_t encode(const {cn}& m, std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq, std::uint8_t* out) noexcept {{\n")
        out.append(f"    std::uint8_t p[{m.max_len}] = {{}};\n")
        for f in m.fields:
            if f.array_len:
                out.append(f"    wire::put_array(p + {f.offset}, m.{f.cpp_name}.data(), {f.array_len});\n")
            else:
                out.append(f"    wire::put(p + {f.offset}, m.{f.cpp_name});\n")
        out.append(f"    return wire::finalize_v2({cn}::kId, {cn}::kCrcExtra, p, {cn}::kLen, sysid, compid, seq, out);\n}}\n\n")
    out.append("}  // namespace mavlink\n}  // namespace te\n")
    return "".join(out)


def gen_xval(messages_by_name: Dict[str, Message]) -> str:
    """Generates test bodies comparing against the reference C library (c_library_v2)."""
    out = [HEADER, "// Included by tests/test_xval.cpp. One block per typed message.\n\n"]
    for name in TYPED_MESSAGES:
        m = messages_by_name[name]
        cn = m.cpp_name
        ln = m.name.lower()
        out.append(f'XVAL_CASE("{m.name}") {{\n')
        out.append(f"    te::mavlink::{cn} mine{{}};\n")
        out.append(f"    mavlink_{ln}_t ref{{}};\n")
        for f in m.fields:
            if f.array_len:
                out.append(f"    for (int i = 0; i < {f.array_len}; ++i) {{ mine.{f.cpp_name}[i] = gen.next<{cpp_type(f)}>(); ref.{f.name}[i] = mine.{f.cpp_name}[i]; }}\n")
            elif f.fixed_value is not None:
                # the reference encoder ignores the struct member and always writes the protocol version
                out.append(f"    CHECK(mine.{f.cpp_name} == {f.fixed_value}); ref.{f.name} = mine.{f.cpp_name};\n")
            else:
                out.append(f"    mine.{f.cpp_name} = gen.next<{cpp_type(f)}>(); ref.{f.name} = mine.{f.cpp_name};\n")
        # direction 1: ours -> reference parser/decoder
        out.append("    {\n")
        out.append("        std::uint8_t buf[te::mavlink::kMaxFrameLen];\n")
        out.append("        const std::size_t n = te::mavlink::encode(mine, 42, 17, 7, buf);\n")
        out.append("        mavlink_message_t msg{};\n")
        out.append("        REQUIRE(ref_parse(buf, n, msg));\n")
        out.append(f"        REQUIRE(msg.msgid == {m.msgid}u);\n")
        out.append(f"        mavlink_{ln}_t got{{}};\n")
        out.append(f"        mavlink_msg_{ln}_decode(&msg, &got);\n")
        for f in m.fields:
            if f.array_len:
                out.append(f"        for (int i = 0; i < {f.array_len}; ++i) CHECK(same(got.{f.name}[i], mine.{f.cpp_name}[i]));\n")
            else:
                out.append(f"        CHECK(same(got.{f.name}, mine.{f.cpp_name}));\n")
        out.append("    }\n")
        # direction 2: reference encoder -> our parser/decoder (MAVLink 2 and, when possible, MAVLink 1)
        out.append("    for (int version = 2; version >= 1; --version) {\n")
        out.append(f"        if (version == 1 && {m.msgid}u > 255u) continue;\n")
        out.append("        mavlink_message_t msg{};\n")
        out.append("        ref_set_version(version);\n")
        out.append(f"        mavlink_msg_{ln}_encode(42, 17, &msg, &ref);\n")
        out.append("        std::uint8_t buf[MAVLINK_MAX_PACKET_LEN];\n")
        out.append("        const std::size_t n = mavlink_msg_to_send_buffer(buf, &msg);\n")
        out.append("        te::mavlink::Frame frame{};\n")
        out.append("        REQUIRE(my_parse(buf, n, frame));\n")
        out.append("        CHECK(frame.version == version);\n")
        out.append(f"        te::mavlink::{cn} got{{}};\n")
        out.append("        REQUIRE(te::mavlink::decode(frame, got));\n")
        for f in m.fields:
            # MAVLink 1 frames carry no extension fields
            guard = "if (version == 2) " if f.extension else ""
            if f.array_len:
                out.append(f"        {guard}for (int i = 0; i < {f.array_len}; ++i) CHECK(same(got.{f.cpp_name}[i], ref.{f.name}[i]));\n")
            else:
                out.append(f"        {guard}CHECK(same(got.{f.cpp_name}, ref.{f.name}));\n")
        out.append("    }\n")
        out.append("    ref_set_version(2);\n")
        out.append("}\n\n")
    return "".join(out)


def write_if_changed(path: str, content: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as fh:
            if fh.read() == content:
                return
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(content)
    print("wrote", os.path.relpath(path, ROOT))


def main() -> int:
    messages: Dict[int, Message] = {}
    enums: Dict[str, Enum] = {}
    load_dialect(TOP_DIALECT, messages, enums, set())
    by_name = {m.name: m for m in messages.values()}
    missing = [n for n in TYPED_MESSAGES if n not in by_name]
    if missing:
        raise SystemExit(f"unknown messages: {missing}")

    gen_dir = os.path.join(ROOT, "include", "te", "mavlink", "generated")
    write_if_changed(os.path.join(gen_dir, "msg_table.inc"), gen_msg_table(messages))
    write_if_changed(os.path.join(gen_dir, "enums.hpp"), gen_enums(enums))
    write_if_changed(os.path.join(gen_dir, "messages.hpp"), gen_messages(by_name))
    write_if_changed(os.path.join(ROOT, "tests", "generated", "xval_cases.inc"), gen_xval(by_name))
    print(f"{len(messages)} messages in table, {len(TYPED_MESSAGES)} typed, {len(ENUMS)} enums")
    return 0


if __name__ == "__main__":
    sys.exit(main())
