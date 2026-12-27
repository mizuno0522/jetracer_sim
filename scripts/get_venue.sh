#!/bin/bash
# 写真から作った立体の会場 (venue.ply、約 130 MB) を GitHub Release から取ってくる (docs/venue.md)。
#   ./scripts/get_venue.sh              # 既定の版 (下の VERSION)
# 出力: $JETRACER_VENUE (既定 ~/jetracer/unity/venue.ply)
set -e
VERSION="${1:-v0.4.0}"
DST="${JETRACER_VENUE:-$HOME/jetracer/unity/venue.ply}"
SHA="d6ee7f593afd5152f846639f7f75f61c99acc9a448c9a7e05da09d4b0aa416d1"
URL="https://github.com/mizuno0522/jetracer_sim/releases/download/${VERSION}/venue.ply"
mkdir -p "$(dirname "$DST")"
TMP="$(mktemp "$DST.XXXXXX")"
trap 'rm -f "$TMP"' EXIT
if [ -n "${VENUE_FILE:-}" ]; then cp "$VENUE_FILE" "$TMP"; else echo "download $URL"; curl -fL --progress-bar -o "$TMP" "$URL"; fi
GOT="$( (sha256sum "$TMP" 2>/dev/null || shasum -a 256 "$TMP") | cut -d' ' -f1)"
if [ "$VERSION" = "v0.4.0" ] && [ "$GOT" != "$SHA" ]; then echo "★ファイルが壊れているか、版が違う: $GOT" >&2; exit 1; fi
chmod 644 "$TMP"; mv "$TMP" "$DST"
echo "完了: $DST"
echo "起動: ros2 launch minicar_sim sim_host.launch.py venue:=$DST"
