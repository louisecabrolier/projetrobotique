"""Surveille rapport_1.html (ou rapport.html) et actualise rapport_final.pdf à chaque sauvegarde."""

import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
OUTPUT_PDF = BASE_DIR / "rapport_final.pdf"


def find_html() -> Path:
    for name in ("rapport_1.html", "rapport.html"):
        candidate = BASE_DIR / name
        if candidate.exists():
            return candidate
    raise FileNotFoundError(f"Aucun fichier rapport_1.html ou rapport.html trouvé dans {BASE_DIR}")


def find_browser() -> str:
    candidates = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    ]
    for path in candidates:
        if Path(path).exists():
            return path
    for cmd in ("google-chrome", "chromium", "chromium-browser", "msedge"):
        found = shutil.which(cmd)
        if found:
            return found
    raise FileNotFoundError("Chrome ou Edge introuvable pour générer le PDF.")


def build_pdf(html_path: Path, pdf_path: Path, browser: str) -> None:
    with tempfile.TemporaryDirectory(prefix="pdf_profile_") as tmp_dir:
        cmd = [
            browser,
            "--headless=new",
            "--disable-gpu",
            f"--user-data-dir={tmp_dir}",
            "--no-pdf-header-footer",
            f"--print-to-pdf={pdf_path}",
            html_path.as_uri(),
        ]
        if os.environ.get("CI"):
            cmd.insert(2, "--no-sandbox")
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main() -> None:
    html_path = find_html()
    browser = find_browser()

    print(f"Source  : {html_path.name}")
    print(f"Sortie  : {OUTPUT_PDF.name}")
    build_pdf(html_path, OUTPUT_PDF, browser)
    print(f"[{time.strftime('%H:%M:%S')}] {OUTPUT_PDF.name} généré.")

    if "--once" in sys.argv:
        return

    print("Surveillance active (Ctrl+C pour arrêter)...")
    last_mtime = html_path.stat().st_mtime_ns
    try:
        while True:
            time.sleep(0.5)
            mtime = html_path.stat().st_mtime_ns
            if mtime != last_mtime:
                last_mtime = mtime
                time.sleep(0.1)  # Laisse l'éditeur finir l'écriture
                build_pdf(html_path, OUTPUT_PDF, browser)
                print(f"[{time.strftime('%H:%M:%S')}] {OUTPUT_PDF.name} actualisé.")
    except KeyboardInterrupt:
        print("\nArrêt de la surveillance.")


if __name__ == "__main__":
    main()
