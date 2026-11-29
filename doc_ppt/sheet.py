# -*- coding: utf-8 -*-
import fitz, glob, os
files = sorted(glob.glob(r"D:\project\hexapod_robot\doc_ppt\render\p*.png"))
cols, tw, th, gap = 3, 480, 270, 10
rows = (len(files) + cols - 1) // cols
W = cols * tw + (cols + 1) * gap
H = rows * th + (rows + 1) * gap
doc = fitz.open()
page = doc.new_page(width=W, height=H)
page.draw_rect(fitz.Rect(0, 0, W, H), color=None, fill=(0.94, 0.95, 0.96))
for i, f in enumerate(files):
    r, c = divmod(i, cols)
    x = gap + c * (tw + gap)
    y = gap + r * (th + gap)
    page.insert_image(fitz.Rect(x, y, x + tw, y + th), filename=f)
out = r"D:\project\hexapod_robot\doc_ppt\render\contact_sheet.png"
page.get_pixmap(dpi=110).save(out)
print(out, W, H, len(files))
