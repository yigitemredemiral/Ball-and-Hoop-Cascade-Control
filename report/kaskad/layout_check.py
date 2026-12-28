import sys, subprocess, tempfile, glob, os, re
from PIL import Image
import numpy as np
pdf = sys.argv[1]; tmp = tempfile.mkdtemp()
subprocess.run(['pdftoppm', '-r', '40', '-gray', pdf, os.path.join(tmp, 'p')], check=True)
txt = subprocess.run(['pdftotext', '-layout', pdf, '-'], capture_output=True, text=True, encoding='utf8', errors='ignore').stdout.split('\f')
files = sorted(glob.glob(os.path.join(tmp, 'p-*.pgm')))
top, bot = 1.2/11.69, 1 - 1.2/11.69
bad, spill = [], []
for i, f in enumerate(files):
    a = np.array(Image.open(f), dtype=float); H = a.shape[0]
    rows = np.where((a[:int(bot*H)+2] < 200).sum(1) > 2)[0]
    fill = 0 if len(rows) == 0 else (rows[-1]/H - top)/(bot - top)
    nxt = txt[i+1].strip().split('\n')[0].strip() if i+1 < len(txt) else ''
    chapter_next = any(nxt.startswith(k) for k in ('Chapter', 'Conclusion', 'References', 'Introduction', 'Contents'))
    section_next = re.match(r'^\d+\.\d+\s+\S', nxt) is not None
    flag = fill < 0.80 and not chapter_next and not section_next and i > 1 and i+1 < len(files)
    tiny = fill < 0.15 and i > 2
    print(f'page {i+1:2d}: {100*fill:5.1f}% full  next: {nxt[:40]}' + ('   <-- GAP' if flag else '') + ('   <-- SPILL' if tiny else ''))
