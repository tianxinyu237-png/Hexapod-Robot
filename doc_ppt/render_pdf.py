# -*- coding: utf-8 -*-
"""WPS 导出 PDF -> PyMuPDF 渲染 PNG（WPS 逐页 Export 不可用时用这条）"""
import os, sys, time
import win32com.client as win32
import fitz

src = os.path.abspath(sys.argv[1])
outdir = os.path.abspath(sys.argv[2] if len(sys.argv) > 2 else "render")
os.makedirs(outdir, exist_ok=True)
pdf = os.path.join(outdir, "_deck.pdf")
if os.path.exists(pdf):
    os.remove(pdf)

app = win32.Dispatch("KWPP.Application")
try:
    app.Visible = True
except Exception:
    pass
try:
    app.DisplayAlerts = 0
except Exception:
    pass

pres = app.Presentations.Open(src, ReadOnly=False, WithWindow=True)
try:
    pres.SaveAs(pdf, 32)          # 32 = ppSaveAsPDF
finally:
    try:
        pres.Close()
    except Exception:
        pass

for _ in range(50):
    if os.path.exists(pdf) and os.path.getsize(pdf) > 5000:
        break
    time.sleep(0.2)

doc = fitz.open(pdf)
print("PDF pages:", doc.page_count)
for i, page in enumerate(doc, 1):
    pix = page.get_pixmap(matrix=fitz.Matrix(1600 / page.rect.width, 1600 / page.rect.width))
    f = os.path.join(outdir, f"p{i:02d}.png")
    pix.save(f)
    print(f"  p{i:02d}  {os.path.getsize(f)//1024:>5d} KB")
doc.close()
print("OK ->", outdir)
