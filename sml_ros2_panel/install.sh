#!/usr/bin/env bash
# Builds the panel and installs it for the desktop app, replacing any earlier
# version: install.sh [lichtblick|foxglove]
set -euo pipefail
cd "$(dirname "$0")"

app=${1:-lichtblick}
case $app in
  lichtblick) folder=.lichtblick-suite ;;
  foxglove) folder=.foxglove-studio ;;
  *)
    echo "Usage: $0 [lichtblick|foxglove]" >&2
    exit 1
    ;;
esac

if ! command -v npm > /dev/null; then
  echo "Building the panel needs Node.js, see https://nodejs.org" >&2
  exit 1
fi
npm ci --no-audit --no-fund
npm run build

id=$(node -p 'const p = require("./package.json"); `${p.publisher}.${p.name}`')
version=$(node -p 'require("./package.json").version')

# The snap packages have a home folder of their own
home=$HOME
for snap in "$HOME/snap/$app"*/current; do
  if [ -d "$snap" ]; then
    home=$snap
  fi
done

extensions=$home/$folder/extensions
mkdir -p "$extensions"
rm -rf "${extensions:?}/${id:?}"-*
mkdir "$extensions/$id-$version"
cp -r dist package.json README.md CHANGELOG.md "$extensions/$id-$version/"
echo "Installed in $extensions/$id-$version. Restart the app to load it."
