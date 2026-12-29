#!/bin/bash
# Fetches ESP Web Tools and changes it to send plain data and check the result.
# Use: make_careful.sh OUTPUT_FOLDER
set -euo pipefail
OUT=$(realpath -m "$1"); T=$(mktemp -d); cd "$T"
npm pack --silent esp-web-tools@10.5.2 js-md5@0.8.3 >/dev/null
mkdir a b; tar xzf esp-web-tools-10.5.2.tgz -C a; tar xzf js-md5-0.8.3.tgz -C b
mkdir -p "$OUT"; cp a/package/dist/web/*.js "$OUT/"; cp b/package/build/md5.min.js "$OUT/"
test "$(grep -o 'compress:!0,reportProgress' "$OUT"/install-dialog-*.js | wc -l)" = 1
sed -i 's/compress:!0,reportProgress/compress:!1,calculateMD5Hash:e=>window.md5(e),reportProgress/' "$OUT"/install-dialog-*.js
grep -q 'compress:!1,calculateMD5Hash' "$OUT"/install-dialog-*.js
node --check "$OUT/md5.min.js"
node -e 'const m=require(process.argv[1]); if(m(new Uint8Array([97,98,99]))!=="900150983cd24fb0d6963f7d28e17f72") throw 1' "$OUT/md5.min.js"
