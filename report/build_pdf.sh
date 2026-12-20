#!/usr/bin/env bash
# HTML -> PDF (A4) with headless Chrome, then the page count: ./build_pdf.sh [file.html ...]
set -euo pipefail
cd "$(dirname "$0")"
[ $# -gt 0 ] || set -- report.html report_short.html pl/raport.html pl/raport_skrocony.html
for f in "$@"; do
    google-chrome --headless=new --disable-gpu --no-pdf-header-footer --print-to-pdf="$PWD/${f%.html}.pdf" "file://$PWD/$f" 2>/dev/null
    echo "${f%.html}.pdf: $(pdfinfo "${f%.html}.pdf" | grep Pages)"
done
