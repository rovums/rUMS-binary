import cv2
import numpy as np
from scipy.interpolate import splprep, PPoly
from PIL import Image
import os

img_path = r'C:/Users/izzumhd/.gemini/antigravity/brain/0051daa1-ebc7-4228-8601-5d2d8d72e76a/.user_uploaded/media_1791825108558_eeb474bd.png'
img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
_, thresh = cv2.threshold(img, 128, 255, cv2.THRESH_BINARY_INV)
contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)

# Target: 512x512
# Head circle is 343x343 centered at (488.5, 489.5)
target_size = 512
scale = 360.0 / 343.0
offset_x = 256.0 - 488.5 * scale
offset_y = 256.0 - 489.5 * scale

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
for idx in [1, 2, 0]: # 1: Head, 2: Eye hole, 0: Chin fin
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

# 1. Main Logo SVG (Transparent background, currentColor fill, perfectly centered head)
logo_svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {target_size} {target_size}" fill="none">
  <path fill-rule="evenodd" clip-rule="evenodd" d="{combined_d}" fill="currentColor" />
</svg>'''

with open('dashboard/src/assets/thekki-logo.svg', 'w', encoding='utf-8') as f:
    f.write(logo_svg)

with open('dashboard/public/thekki-logo.svg', 'w', encoding='utf-8') as f:
    f.write(logo_svg)

# 2. Browser Tab Favicon SVG (White circular badge, like GitHub)
favicon_svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {target_size} {target_size}">
  <!-- Outer White Circle Badge (matching GitHub icon pattern) -->
  <circle cx="256" cy="256" r="248" fill="#FFFFFF" />
  <!-- Centered Dark Thekki Orca Silhouette -->
  <path fill-rule="evenodd" clip-rule="evenodd" d="{combined_d}" fill="#0F172A" />
</svg>'''

with open('dashboard/public/favicon.svg', 'w', encoding='utf-8') as f:
    f.write(favicon_svg)

# 3. Raster Favicons (PNG 32x32, 192x192, ICO)
orig = Image.open(img_path).convert('RGBA')
orig_arr = np.array(orig)
gray = cv2.cvtColor(orig_arr, cv2.COLOR_RGBA2GRAY)
_, thresh_logo = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY_INV)

h, w = thresh_logo.shape
mask = np.zeros((h+2, w+2), np.uint8)
outside = thresh_logo.copy()
cv2.floodFill(outside, mask, (0, 0), 128)
logo_alpha = np.where(outside == 128, 0, 255).astype(np.uint8)

# Head center in original is 488.5, 489.5
# We crop a 490x490 window centered at (489, 490)
crop_rad = 225
cx_orig, cy_orig = 489, 490
x1, y1 = cx_orig - crop_rad, cy_orig - crop_rad
x2, y2 = cx_orig + crop_rad, cy_orig + crop_rad
cropped_logo = logo_alpha[y1:y2, x1:x2]

# Scale cropped window to fit circle
target_logo_dim = 360
resized_logo = cv2.resize(cropped_logo, (target_logo_dim, target_logo_dim), interpolation=cv2.INTER_LANCZOS4)

result = np.zeros((target_size, target_size, 4), dtype=np.uint8)
cv2.circle(result, (256, 256), 248, (255, 255, 255, 255), -1, cv2.LINE_AA)

pos_x = (target_size - target_logo_dim) // 2
pos_y = (target_size - target_logo_dim) // 2

logo_norm = (resized_logo.astype(float) / 255.0)[:, :, None]
dark_color = np.array([15, 23, 42, 255], dtype=float)

roi = result[pos_y:pos_y+target_logo_dim, pos_x:pos_x+target_logo_dim]
blended = roi * (1.0 - logo_norm) + dark_color * logo_norm
result[pos_y:pos_y+target_logo_dim, pos_x:pos_x+target_logo_dim] = blended.astype(np.uint8)

fav_img = Image.fromarray(result)
fav_img.save('dashboard/public/favicon.png')
fav_img.resize((32, 32), Image.Resampling.LANCZOS).save('dashboard/public/favicon-32x32.png')
fav_img.resize((192, 192), Image.Resampling.LANCZOS).save('dashboard/public/favicon-192x192.png')
fav_img.save('dashboard/public/favicon.ico', sizes=[(16,16), (32,32), (48,48), (64,64)])

print("Successfully regenerated all assets with head-centered optical alignment!")
