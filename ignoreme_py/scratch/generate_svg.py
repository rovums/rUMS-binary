import cv2
import numpy as np
from scipy.interpolate import splprep, PPoly
import os

img_path = r'C:/Users/izzumhd/.gemini/antigravity/brain/0051daa1-ebc7-4228-8601-5d2d8d72e76a/.user_uploaded/media_1791825108558_eeb474bd.png'
img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
_, thresh = cv2.threshold(img, 128, 255, cv2.THRESH_BINARY_INV)
contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)

all_pts = np.vstack([contours[0], contours[1]])
min_x, min_y, w, h = cv2.boundingRect(all_pts)

target_size = 512
margin = 32
content_size = target_size - 2 * margin
scale = content_size / max(w, h)
offset_x = margin + (content_size - w * scale) / 2.0 - min_x * scale
offset_y = margin + (content_size - h * scale) / 2.0 - min_y * scale

def contour_to_beziers(cnt, s_factor=0.3):
    pts = cnt.squeeze()
    step = 2 if len(pts) > 100 else 1
    pts = pts[::step]
    x, y = pts[:, 0].astype(float), pts[:, 1].astype(float)
    x = np.append(x, x[0])
    y = np.append(y, y[0])
    tck, u = splprep([x, y], s=len(x)*s_factor, per=True, k=3)
    pp_x = PPoly.from_spline((tck[0], tck[1][0], tck[2]))
    pp_y = PPoly.from_spline((tck[0], tck[1][1], tck[2]))
    
    beziers = []
    breaks = pp_x.x
    valid_breaks = [b for b in breaks if -1e-6 <= b <= 1.000001]
    
    for i in range(len(valid_breaks) - 1):
        t0 = valid_breaks[i]
        t1 = valid_breaks[i+1]
        dt = t1 - t0
        if dt < 1e-6:
            continue
        orig_i = np.where(np.isclose(breaks, t0))[0][0]
        cx = pp_x.c[:, orig_i]
        cy = pp_y.c[:, orig_i]
        
        p0 = (cx[3], cy[3])
        p3 = (cx[0]*dt**3 + cx[1]*dt**2 + cx[2]*dt + cx[3],
              cy[0]*dt**3 + cy[1]*dt**2 + cy[2]*dt + cy[3])
        p1 = (p0[0] + cx[2]*dt/3.0, p0[1] + cy[2]*dt/3.0)
        tan_x = 3*cx[0]*dt**2 + 2*cx[1]*dt + cx[2]
        tan_y = 3*cy[0]*dt**2 + 2*cy[1]*dt + cy[2]
        p2 = (p3[0] - tan_x*dt/3.0, p3[1] - tan_y*dt/3.0)
        beziers.append((p0, p1, p2, p3))
    return beziers

paths_d = []
for idx in [1, 2, 0]:
    bez = contour_to_beziers(contours[idx])
    d = []
    for j, (p0, p1, p2, p3) in enumerate(bez):
        s0 = (p0[0]*scale + offset_x, p0[1]*scale + offset_y)
        s1 = (p1[0]*scale + offset_x, p1[1]*scale + offset_y)
        s2 = (p2[0]*scale + offset_x, p2[1]*scale + offset_y)
        s3 = (p3[0]*scale + offset_x, p3[1]*scale + offset_y)
        if j == 0:
            d.append(f'M {s0[0]:.2f} {s0[1]:.2f}')
        d.append(f'C {s1[0]:.2f} {s1[1]:.2f}, {s2[0]:.2f} {s2[1]:.2f}, {s3[0]:.2f} {s3[1]:.2f}')
    d.append('Z')
    paths_d.append(' '.join(d))

combined_d = ' '.join(paths_d)

svg_content = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {target_size} {target_size}" fill="none">
  <path fill-rule="evenodd" clip-rule="evenodd" d="{combined_d}" fill="currentColor" />
</svg>'''

# Make sure directories exist
os.makedirs('dashboard/src/assets', exist_ok=True)
os.makedirs('dashboard/public', exist_ok=True)

with open('dashboard/src/assets/thekki-logo.svg', 'w', encoding='utf-8') as f:
    f.write(svg_content)

with open('dashboard/public/thekki-logo.svg', 'w', encoding='utf-8') as f:
    f.write(svg_content)

with open('dashboard/public/favicon.svg', 'w', encoding='utf-8') as f:
    f.write(svg_content)

print('SVG files written successfully!')
print('Combined D length:', len(combined_d))
