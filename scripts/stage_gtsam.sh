#!/bin/sh
#
# Stage the GTSAM native libraries so the JavaCPP JNI shim can link against
# them and the runtime can find them next to the shim.
#
# GTSAM builds:
#
#   macOS : libgtsam.4.2.0.dylib  - the real library
#           libgtsam.4.dylib       - the ABI version alias
#           libgtsam.dylib         - the convenience symlink
#
#   Linux : libgtsam.so.4.2.0     - the real library
#           libgtsam.so.4          - the ABI version alias
#           libgtsam.so            - the convenience symlink
#
# plus the bundled third-party libraries it links against:
#
#   libmetis-gtsam.dylib / .so    - nested dissection partitioning
#
# and the Boost 1.90 runtime libraries GTSAM depends on:
#
#   libboost_serialization / filesystem / thread / date_time / chrono /
#   atomic / system / regex / timer
#
# On macOS the real library records its install name as an absolute path
# pointing at the build tree, and the Boost libraries use @rpath, so both
# have to be rewritten to @loader_path/... before the shim is linked
# against them.
#
# On Linux the equivalents are the ELF SONAME plus an $ORIGIN rpath, both
# handled by patchelf.
#
# Written for POSIX /bin/sh, because Maven's exec-maven-plugin runs it
# with /bin/sh (bash 3.2 in POSIX mode on macOS, dash on Linux, no arrays
# or process substitution).
#
# Usage: scripts/stage_gtsam.sh <gtsam-home> <boost-home> <linkdir> <platform>
set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=../../scripts/native_tools.sh
. "$SCRIPT_DIR/../../scripts/native_tools.sh"

GTSAM_HOME="${1:?usage: stage_gtsam.sh <gtsam-home> <boost-home> <linkdir> <platform>}"
BOOST_HOME="${2:?usage: stage_gtsam.sh <gtsam-home> <boost-home> <linkdir> <platform>}"
LINKDIR="${3:?usage: stage_gtsam.sh <gtsam-home> <boost-home> <linkdir> <platform>}"
PLATFORM="${4:-macosx-arm64}"

case "$PLATFORM" in
  macosx-arm64|macosx-x86_64) LIB_SUBDIR="build-gtsam/gtsam" ;;
  linux-x86_64|linux-aarch64) LIB_SUBDIR="build-gtsam-linux/gtsam" ;;
  *) echo "stage_gtsam.sh: unsupported platform '$PLATFORM'" >&2; exit 1 ;;
esac

# The build tree has been through a couple of layouts: the older one
# used "build/gtsam", the current one uses "build-gtsam/gtsam" (macOS)
# or "build-gtsam-linux/gtsam" (Linux).  All of them are accepted, so
# the script works with any of the trees.
SRC_LIBDIR="$GTSAM_HOME/$LIB_SUBDIR"
if [ ! -d "$SRC_LIBDIR" ]; then
  for candidate in "$GTSAM_HOME/build-gtsam/gtsam" "$GTSAM_HOME/build-gtsam-linux/gtsam" "$GTSAM_HOME/build/gtsam"; do
    if [ -d "$candidate" ]; then
      SRC_LIBDIR="$candidate"
      break
    fi
  done
fi
METIS_LIBDIR="$(dirname "$SRC_LIBDIR")/3rdparty/metis/libmetis"
BOOST_LIBDIR="$BOOST_HOME/lib"

# The Boost runtime libraries are not needed to *parse* the headers, only
# to link the JNI shim and to run it.  They were built once and staged
# into the link directory; the source tree that held them is gone, so
# fall back to whatever is already staged.
if [ ! -d "$BOOST_HOME/lib" ] && { [ -f "$LINKDIR/libboost_serialization.dylib" ] || \
                                   [ -f "$LINKDIR/libboost_serialization.so" ]; }; then
  BOOST_LIBDIR="$LINKDIR"
fi

if [ ! -d "$SRC_LIBDIR" ]; then
  # The build tree may have been cleaned after a first successful stage.
  # In that case the libraries are already sitting in the link directory,
  # and there is nothing left to copy -- only the install names still
  # need to be rewritten, which the loop below takes care of.
  if [ -f "$LINKDIR/libgtsam.4.2.0.dylib" ] || [ -f "$LINKDIR/libgtsam.so.4.2.0" ]; then
    echo "stage_gtsam.sh: no build tree at $SRC_LIBDIR, reusing the staged libraries"
  else
    echo "stage_gtsam.sh: no built library at $SRC_LIBDIR" >&2
    echo "  build it first with scripts/build_gtsam.sh" >&2
    exit 1
  fi
fi

mkdir -p "$LINKDIR"

LIST="$(mktemp)"
DEPS="$(mktemp)"
trap 'rm -f "$LIST" "$DEPS"' EXIT

# ── Copy the GTSAM libraries ───────────────────────────────────────────
if [ -d "$SRC_LIBDIR" ]; then
  for f in "$SRC_LIBDIR"/libgtsam*.dylib "$SRC_LIBDIR"/libgtsam*.so*; do
    [ -e "$f" ] || continue
    base="$(basename "$f")"
    if [ -L "$f" ]; then
      real="$(python3 -c "import os,sys;print(os.path.realpath(os.path.abspath(sys.argv[1])))" "$f")"
      cp -f "$real" "$LINKDIR/$base"
    else
      cp -f "$f" "$LINKDIR/$base"
    fi
    chmod u+w "$LINKDIR/$base"
    echo "  staged $base"
  done
fi

# ── Copy the bundled metis library ─────────────────────────────────────
if [ -f "$METIS_LIBDIR/libmetis-gtsam.dylib" ]; then
  cp -f "$METIS_LIBDIR/libmetis-gtsam.dylib" "$LINKDIR/"
  chmod u+w "$LINKDIR/libmetis-gtsam.dylib"
  echo "  staged libmetis-gtsam.dylib"
elif [ -f "$METIS_LIBDIR/libmetis-gtsam.so" ]; then
  cp -f "$METIS_LIBDIR/libmetis-gtsam.so" "$LINKDIR/"
  chmod u+w "$LINKDIR/libmetis-gtsam.so"
  echo "  staged libmetis-gtsam.so"
fi

# ── Copy the Boost runtime libraries ───────────────────────────────────
if [ -d "$BOOST_LIBDIR" ]; then
  for f in "$BOOST_LIBDIR"/libboost_*.dylib "$BOOST_LIBDIR"/libboost_*.so "$BOOST_LIBDIR"/libboost_*.so.*; do
    [ -e "$f" ] || continue
    base="$(basename "$f")"
    if [ -L "$f" ]; then
      real="$(python3 -c "import os,sys;print(os.path.realpath(os.path.abspath(sys.argv[1])))" "$f")"
      cp -f "$real" "$LINKDIR/$base"
    else
      # The fallback above may point BOOST_LIBDIR at the link directory
      # itself, in which case the library is already where it belongs.
      if [ "$(cd "$(dirname "$f")" && pwd)/$(basename "$f")" != \
           "$(cd "$LINKDIR" && pwd)/$base" ]; then
        cp -f "$f" "$LINKDIR/$base"
      fi
    fi
    chmod u+w "$LINKDIR/$base"
  done
fi

# ── Rewrite every install name / SONAME ────────────────────────────────
# This covers both the absolute paths recorded in the build tree and the
# @rpath references used by the Boost libraries.
#
# The symlinks are skipped: a symlink and the file it points at are the
# same file, so rewriting the id of the symlink would name the *real*
# library after the symlink.  The result is a library that the loader
# looks for under a name that is not in the jar.
case "$(native_platform_kind)" in
  mac)
    for lib in "$LINKDIR"/*.dylib; do
      [ -e "$lib" ] || continue
      [ -L "$lib" ] && continue
      native_needed_paths "$lib" > "$DEPS" || true
      while IFS= read -r dep; do
        [ -n "$dep" ] || continue
        base="$(basename "$dep")"
        case "$base" in
          libgtsam*|libmetis*|libboost_*)
            # The Boost libraries refer to each other by their versioned
            # name ("libboost_container.1.90.0.dylib"), but the loader
            # extracts a library by the name that is listed for it, and
            # the unversioned name is the one that is listed.  The
            # reference is pointed at the unversioned file, so that only
            # the unversioned files have to be present at runtime.
            #
            #   libboost_container.1.90.0.dylib -> libboost_container.dylib
            unversioned="$(echo "$base" | sed -E 's/\.[0-9]+\.[0-9]+\.[0-9]+\.dylib$/.dylib/')"
            if [ "$unversioned" != "$base" ] && [ -f "$LINKDIR/$unversioned" ]; then
              base="$unversioned"
            fi
            current="$dep"
            if [ "$current" != "@loader_path/$base" ]; then
              native_change_needed "$lib" "$current" "@loader_path/$base"
            fi
            ;;
        esac
      done < "$DEPS"

      # The id has to name THIS file, not whatever the library used to be
      # called: a self-reference makes the loader look for a missing file.
      own_base="$(basename "$lib")"
      own_id="$(native_soname "$lib")"
      if [ -n "$own_id" ] && [ "$own_id" != "@loader_path/$own_base" ]; then
        native_set_id "$lib" "@loader_path/$own_base"
      fi
    done
    ;;
  *)
    # Linux: the SONAME has to match the file name so that the dynamic
    # loader can match NEEDED entries against the staged files, and an
    # $ORIGIN rpath makes the shim find its siblings next to itself.
    for lib in "$LINKDIR"/*.so "$LINKDIR"/*.so.*; do
      [ -e "$lib" ] || continue
      [ -L "$lib" ] && continue
      own_base="$(basename "$lib")"
      own_id="$(native_soname "$lib")"
      if [ -n "$own_id" ] && [ "$own_id" != "$own_base" ]; then
        native_set_id "$lib" "$own_base"
      fi
      native_add_rpath "$lib" '$ORIGIN'
    done
    # The linker wants the unversioned names.
    native_make_dev_symlinks "$LINKDIR" "libgtsam.so.*" libgtsam
    native_make_dev_symlinks "$LINKDIR" "libboost_*.so.*" libboost_
    ;;
esac

# ── Recreate the convenience symlinks ──────────────────────────────────
cd "$LINKDIR"
case "$(native_platform_kind)" in
  mac)
    if [ -e libgtsam.4.2.0.dylib ] && [ ! -L libgtsam.4.2.0.dylib ]; then
      ln -sf libgtsam.4.2.0.dylib libgtsam.dylib
    fi
    ;;
  *)
    if [ -e libgtsam.so.4.2.0 ] && [ ! -L libgtsam.so.4.2.0 ]; then
      ln -sf libgtsam.so.4.2.0 libgtsam.so
    fi
    ;;
esac

# ── Copy the libraries next to the JNI shim ────────────────────────────
# The shim lands in target/native/org/bytedeco/gtsam/<platform>/ (and in
# target/classes/... for the copy on the class path), and the runtime
# finds the libraries through @loader_path / $ORIGIN, so they have to sit
# next to the shim.  They are copied as *real* files: a symlink would not
# survive the trip through the jar.
#
# The symlinks of the link directory are skipped, and the real library
# is copied under the name of the symlink as well, because the shim
# refers to the library by that name.
for d in \
  "$(dirname "$LINKDIR")/native/org/bytedeco/gtsam/$PLATFORM" \
  "$(dirname "$LINKDIR")/classes/org/bytedeco/gtsam/$PLATFORM"
do
  [ -d "$d" ] || continue
  for f in "$LINKDIR"/libgtsam*.dylib "$LINKDIR"/libgtsam*.so* \
           "$LINKDIR"/libmetis-gtsam.dylib "$LINKDIR"/libmetis-gtsam.so \
           "$LINKDIR"/libboost_*.dylib "$LINKDIR"/libboost_*.so "$LINKDIR"/libboost_*.so.*
  do
    [ -e "$f" ] || continue
    base="$(basename "$f")"
    [ -L "$f" ] && continue
    cp -f "$f" "$d/$base" 2>/dev/null || true
  done
  # The convenience name of the library, as a real file: the shim links
  # against "gtsam.4.2.0", but the loader resolves the name that the
  # install name of the library records.
  if [ -f "$LINKDIR/libgtsam.4.2.0.dylib" ]; then
    cp -f "$LINKDIR/libgtsam.4.2.0.dylib" "$d/libgtsam.dylib" 2>/dev/null || true
  fi
  if [ -f "$LINKDIR/libgtsam.so.4.2.0" ]; then
    cp -f "$LINKDIR/libgtsam.so.4.2.0" "$d/libgtsam.so" 2>/dev/null || true
  fi
  echo "  staged the runtime libraries into $d"
done

echo "stage_gtsam.sh: staged GTSAM into $LINKDIR"
