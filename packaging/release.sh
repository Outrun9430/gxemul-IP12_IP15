#!/usr/bin/env bash
# Builds a Windows release zip of the SGI (IP6/IP12/IP15) fork from a git tag:
#
#   packaging/release.sh TAG PREV_ZIP [OUTDIR]
#   packaging/release.sh v1.0.36-sgi.9 dist/gxemul-rp-1.0.36-sgi.8-windows-x86_64.zip
#
# Tags are v<upstream GXemul version>-sgi.<N>: 1.0.36 is the GXemul release the
# fork is based on, N counts the fork's releases (sgi.8 followed ip15.4; a
# rebase on a newer GXemul starts again at sgi.1). The build reports the tag
# without the v as its version (GXEMUL_VERSION).
#
# 1. git worktree add (detached) a clean checkout of TAG, in OUTDIR;
# 2. ./configure and make -j8 there in MSYS2 UCRT64 (C:/msys64, or $MSYS2_ROOT);
# 3. unpack PREV_ZIP (the previous release: README, licenses, SDL2.dll, doc/)
#    and rename its top folder to gxemul-rp-<TAG without v>-windows-x86_64;
# 4. put in the new gxemul.exe, IP15.md, IP12.md (and sgi_ip15_mkioprom.py,
#    if the previous zip had it);
# 5. zip it with Python's zipfile (forward slashes; PowerShell's
#    Compress-Archive writes backslashes), print its size and sha256;
# 6. remove the worktree.
#
# OUTDIR (default dist/) gets the zip and the staging folder. The script
# makes no tags, pushes nothing and does not touch GitHub. Run it from Git
# Bash or MSYS2 on Windows, with python on PATH.
set -euo pipefail

if [ $# -lt 2 ]; then
  sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
  exit 2
fi
tag=$1
prev_zip=$(cd "$(dirname "$2")" && pwd)/$(basename "$2")
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && git rev-parse --show-toplevel)
outdir=${3:-$repo/dist}
mkdir -p "$outdir"
outdir=$(cd "$outdir" && pwd)
msys=${MSYS2_ROOT:-/c/msys64}

[ -f "$prev_zip" ] || { echo "no such zip: $prev_zip" >&2; exit 1; }
git -C "$repo" rev-parse -q --verify "refs/tags/$tag^{commit}" > /dev/null ||
  { echo "no such tag: $tag" >&2; exit 1; }
[ -x "$msys/usr/bin/bash.exe" ] || { echo "no MSYS2 at $msys" >&2; exit 1; }

version=${tag#v}
name=gxemul-rp-$version-windows-x86_64
wt=$outdir/build-$version
stage=$outdir/stage-$version
zip=$outdir/$name.zip

cleanup() {
  if [ -d "$wt" ]; then
    git -C "$repo" worktree remove --force "$wt" || true
  fi
}
trap cleanup EXIT

echo "== checkout $tag in $wt"
[ -e "$wt" ] && { echo "$wt exists; remove it first" >&2; exit 1; }
git -C "$repo" worktree add --detach "$wt" "$tag"

echo "== build (MSYS2 UCRT64)"
# MSYS2's bash takes a POSIX path; Git Bash and MSYS2 both use /c/...
MSYSTEM=UCRT64 CHERE_INVOKING=1 "$msys/usr/bin/bash.exe" -l -c "
  set -e
  cd '$wt'
  SDL2_CONFIG=/ucrt64/bin/sdl2-config GXEMUL_VERSION='$version' \
    CC=gcc CC_FOR_BUILD=gcc ./configure > configure.log 2>&1 ||
    { tail -20 configure.log; exit 1; }
  make -j8 > make.log 2>&1 || { tail -30 make.log; exit 1; }
"
[ -f "$wt/gxemul.exe" ] || { echo "no gxemul.exe was built" >&2; exit 1; }

echo "== stage $name from $(basename "$prev_zip")"
rm -rf "$stage" "$zip"
mkdir -p "$stage"
python - "$prev_zip" "$stage" "$name" <<'EOF'
import os, sys, zipfile
src, stage, name = sys.argv[1:4]
z = zipfile.ZipFile(src)
tops = {n.split('/', 1)[0] for n in z.namelist()}
if len(tops) != 1:
    sys.exit("expected one top folder in %s, found %s" % (src, sorted(tops)))
z.extractall(stage)
os.rename(os.path.join(stage, tops.pop()), os.path.join(stage, name))
EOF
dst=$stage/$name
cp "$wt/gxemul.exe" "$wt/IP15.md" "$wt/IP12.md" "$dst/"
if [ -f "$dst/sgi_ip15_mkioprom.py" ] && [ -f "$wt/experiments/sgi_ip15_mkioprom.py" ]; then
  cp "$wt/experiments/sgi_ip15_mkioprom.py" "$dst/"
fi

echo "== zip"
python - "$stage" "$name" "$zip" <<'EOF'
import os, sys, zipfile, hashlib
stage, name, out = sys.argv[1:4]
root = os.path.join(stage, name)
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as z:
    for d, dirs, files in os.walk(root):
        dirs.sort()
        for f in sorted(files):
            p = os.path.join(d, f)
            arc = os.path.relpath(p, stage).replace(os.sep, '/')
            z.write(p, arc)
h = hashlib.sha256(open(out, 'rb').read()).hexdigest()
print("zip:    %s\nsize:   %d bytes\nsha256: %s" % (out, os.path.getsize(out), h))
EOF
(cd "$dst" && timeout 20 ./gxemul.exe -h < /dev/null 2>&1 | head -1) || true
echo "== done (worktree removed on exit; staging left in $stage)"
