"""Convert literal Chinese characters in C++ string literals to UTF-8 byte
escapes wrapped in QString::fromUtf8.

Reason: VS 2017 14.16 on a CN-locale Windows host mis-handles BOTH raw UTF-8
source bytes AND \\uXXXX universal character names in QStringLiteral. The only
fully reliable encoding is a raw `\\xNN` byte string interpreted at runtime by
QString::fromUtf8 — neither the source-charset decoder nor the lexer's UCN
handler gets in the way.

What we rewrite:
  QStringLiteral("...Chinese...")          → QString::fromUtf8("\\xNN...\\xNN...")
  QString("...Chinese...")                 → QString::fromUtf8("\\xNN...\\xNN...")
  QString(QLatin1String("...Chinese..."))  → not touched (rare)
  QStringLiteral("ASCII only")             → not touched (no overhead)

Strings inside comments are not rewritten.
"""

import os
import re

ROOT = "src"
EXTS = (".cpp", ".h")

LINE_COMMENT_RE = re.compile(r"//[^\n]*")
BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)


def has_non_ascii(s: str) -> bool:
    return any(ord(c) >= 0x80 for c in s)


def to_byte_escapes(s: str) -> str:
    """Encode the string body as UTF-8 byte escapes, preserving existing
    backslash escape sequences when they reference ASCII (e.g. \\n, \\t, \\\")."""
    out = []
    i = 0
    while i < len(s):
        c = s[i]
        if c == "\\" and i + 1 < len(s):
            # Keep escape sequences as-is. They're ASCII-only by definition.
            nxt = s[i + 1]
            if nxt in ("n", "t", "r", "v", "f", "b", "a", "\\", "'", '"', "?", "0"):
                out.append(s[i : i + 2])
                i += 2
                continue
            # \xNN — consume two hex digits
            if nxt == "x":
                j = i + 2
                while j < len(s) and s[j] in "0123456789abcdefABCDEF" and j - (i + 2) < 2:
                    j += 1
                out.append(s[i:j])
                i = j
                continue
            # \uNNNN — convert to UTF-8 byte escapes
            if nxt == "u" and i + 5 < len(s):
                hexpart = s[i + 2 : i + 6]
                if all(h in "0123456789abcdefABCDEF" for h in hexpart):
                    cp = int(hexpart, 16)
                    for b in chr(cp).encode("utf-8"):
                        out.append(f"\\x{b:02X}")
                    i += 6
                    continue
            # Otherwise pass through (rare)
            out.append(s[i : i + 2])
            i += 2
            continue
        if ord(c) >= 0x80:
            for b in c.encode("utf-8"):
                out.append(f"\\x{b:02X}")
            i += 1
            continue
        out.append(c)
        i += 1
    return "".join(out)


# Match QStringLiteral("...") or QString("...") where "..." may contain
# escapes. Capture the wrapper name and the string body.
WRAPPED_RE = re.compile(
    r'(QStringLiteral|QString)\s*\(\s*"((?:\\.|[^"\\])*)"\s*\)'
)


def replace_in_code(code: str) -> tuple[str, int]:
    comment_spans = []
    for m in LINE_COMMENT_RE.finditer(code):
        comment_spans.append((m.start(), m.end()))
    for m in BLOCK_COMMENT_RE.finditer(code):
        comment_spans.append((m.start(), m.end()))

    def in_comment(pos: int) -> bool:
        for a, b in comment_spans:
            if a <= pos < b:
                return True
        return False

    parts = []
    last = 0
    replaced = 0
    for m in WRAPPED_RE.finditer(code):
        if in_comment(m.start()):
            continue
        wrapper, body = m.group(1), m.group(2)
        # Was the original body non-ASCII (so a rewrite is needed)?
        original_needs_rewrite = False
        # Either raw non-ASCII chars, or \u escapes (which also misbehave on
        # this MSVC version).
        if has_non_ascii(body):
            original_needs_rewrite = True
        elif re.search(r"\\u[0-9A-Fa-f]{4}", body):
            original_needs_rewrite = True
        if not original_needs_rewrite:
            continue
        new_body = to_byte_escapes(body)
        parts.append(code[last : m.start()])
        parts.append(f'QString::fromUtf8("{new_body}")')
        last = m.end()
        replaced += 1
    parts.append(code[last:])
    return "".join(parts), replaced


def main():
    patched = []
    for dp, _, files in os.walk(ROOT):
        for f in files:
            if not f.endswith(EXTS):
                continue
            p = os.path.join(dp, f).replace("\\", "/")
            with open(p, "rb") as fh:
                raw = fh.read()
            bom = b""
            data = raw
            if raw.startswith(b"\xef\xbb\xbf"):
                bom = b"\xef\xbb\xbf"
                data = raw[3:]
            try:
                text = data.decode("utf-8")
            except UnicodeDecodeError:
                continue
            new_text, n = replace_in_code(text)
            if n == 0:
                continue
            with open(p, "wb") as fh:
                fh.write(bom + new_text.encode("utf-8"))
            patched.append((p, n))
    for p, n in patched:
        print(f"  {p}: {n} literals rewritten")
    print(f"Total: {len(patched)} files")


if __name__ == "__main__":
    main()
