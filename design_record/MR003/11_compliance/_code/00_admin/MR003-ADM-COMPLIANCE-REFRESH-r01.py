"""Re-make thumbnails from compliance_figs\\*.png and re-anchor them in the Rules sheet.
Use after overwriting a figure with a SolidWorks screenshot OF THE SAME FILE NAME.
Run from the folder that holds the xlsx:  python MR003-ADM-COMPLIANCE-REFRESH-r01.py
Needs openpyxl + pillow. (openpyxl drops images on load, so all thumbnails are re-added.)"""
import os
from openpyxl import load_workbook
from openpyxl.drawing.image import Image as XImg
from PIL import Image
X='MR003-ADM-COMPLIANCE-DATA-r01.xlsx'; D='compliance_figs'; T=os.path.join(D,'thumbs'); os.makedirs(T,exist_ok=True)
wb=load_workbook(X); ws=wb['Rules']
for r in range(2,ws.max_row+1):
    fn=ws.cell(r,12).value
    if not fn or not os.path.exists(os.path.join(D,fn)): continue
    t=os.path.join(T,fn.replace('.png','_thumb.png')); im=Image.open(os.path.join(D,fn)); im.thumbnail((220,120)); im.save(t)
    ws.add_image(XImg(t),f'M{r}'); ws.row_dimensions[r].height=92
wb.save(X); print('refreshed',X)
