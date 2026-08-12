"""Patch all source/UI files in src/ and ui/ to start with UTF-8 BOM if they
contain any non-ASCII bytes. MSVC's /utf-8 flag is unreliable on BOM-less
files in mixed projects — the safest cross-toolchain answer is to give every
file an explicit BOM so the encoding is unambiguous.
"""
import os
import sys

BOM = b"\xef\xbb\xbf"
ROOTS = ["src", "ui"]
EXTS = (".cpp", ".h", ".ui")

patched = []
skipped_pure_ascii = []
already_bom = []

for root in ROOTS:
    for dp, _, files in os.walk(root):
        for f in files:
            if not f.endswith(EXTS):
                continue
            p = os.path.join(dp, f).replace("\\", "/")
            with open(p, "rb") as fh:
                data = fh.read()
            if data.startswith(BOM):
                already_bom.append(p)
                continue
            has_high = any(b >= 0x80 for b in data)
            if not has_high:
                skipped_pure_ascii.append(p)
                continue
            with open(p, "wb") as fh:
                fh.write(BOM + data)
            patched.append(p)

print("BOM added to:")
for p in patched:
    print(" ", p)
print("Already had BOM:", len(already_bom))
print("Pure ASCII (no BOM needed):", len(skipped_pure_ascii))
print("Total patched:", len(patched))
