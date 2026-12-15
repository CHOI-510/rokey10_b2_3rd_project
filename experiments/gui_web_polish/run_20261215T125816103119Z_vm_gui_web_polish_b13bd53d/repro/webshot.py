import sys
from playwright.sync_api import sync_playwright
out, width = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 1280
with sync_playwright() as p:
    b = p.chromium.launch(); pg = b.new_page(viewport={'width': width, 'height': 900})
    errs = []; pg.on('pageerror', lambda e: errs.append(str(e)))
    pg.goto('http://localhost:8766/index.html?demo=1'); pg.wait_for_timeout(1500)
    pg.screenshot(path=out, full_page=True); print('errors', errs); b.close()
