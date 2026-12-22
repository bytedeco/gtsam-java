#!/bin/sh
# ★ Prepare the GTSAM headers for the JavaCPP parser ★
#
# The JavaCPP Parser cannot digest a handful of GTSAM's constructs, so
# the headers are patched before the parse.  The patches rewrite the
# headers in place, which means they must NOT be applied to the tree
# the library itself is built from -- a patched header would then be
# compiled into the library, and the patches (which remove methods and
# rewrite signatures) would change the ABI of the library the shim
# links against.
#
# So the headers are copied into a separate "parse tree" first, and
# only that copy is patched.  The library keeps building against the
# pristine tree.
#
# Usage:
#   scripts/prepare_parse_tree.sh <pristine-gtsam-dir> <parse-tree-dir>
set -e

PRISTINE="$1"
PARSE="$2"

if [ -z "$PRISTINE" ] || [ -z "$PARSE" ]; then
    echo "usage: $0 <pristine-gtsam-dir> <parse-tree-dir>" >&2
    exit 2
fi

# The parse tree is a copy of the pristine tree, but the build
# directory is left out: it holds the generated config.h and
# dllexport.h, which are added to the include path separately.
rm -rf "$PARSE"
mkdir -p "$PARSE"
tar -cf - -C "$PRISTINE" --exclude=build --exclude=build-gtsam . | tar -xf - -C "$PARSE"

# The generated headers have to be in the parse tree as well, so that
# the include paths of the parse tree are self-contained.
#
# The platform build tree comes first: it holds the config.h the native
# library was actually compiled with.  The older, unqualified "build"
# directory may hold a config.h from a different platform and a different
# Eigen version, and GTSAM's Vector.h turns such a mismatch into a
# static_assert ("GTSAM was built against a different version of Eigen"),
# which is exactly what the shim must not inherit.
if [ -d "$PRISTINE/build-gtsam-linux/gtsam" ]; then
    mkdir -p "$PARSE/build"
    cp -R "$PRISTINE/build-gtsam-linux/gtsam/." "$PARSE/build/gtsam/"
elif [ -d "$PRISTINE/build/gtsam" ]; then
    mkdir -p "$PARSE/build"
    cp -R "$PRISTINE/build/gtsam" "$PARSE/build/gtsam"
fi

# Patch the copy.  The script is idempotent, so running it again on an
# already-patched tree does nothing.
python3 "$(dirname "$0")/patch_gtsam_headers.py" "$PARSE"

echo "prepare_parse_tree.sh: parse tree ready at $PARSE"
