import cv2
import numpy as np
from PIL import Image
import re

# Read SVG path from dashboard/src/assets/thekki-logo.svg
with open('dashboard/src/assets/thekki-logo.svg', 'r', encoding='utf-8') as f:
    svg_txt = f.read()

d_match = re.search(r'd="([^"]+)"', svg_txt)
d_str = d_match.group(1)

# Generate favicon.svg with white circular background (identical pattern to GitHub's tab icon)
scale = 0.78
offset = (512 - 512 * scale) / 2 # 56.32

favicon_svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512">
  <!-- Outer White Circle Badge (like GitHub tab logo) -->
  <circle cx="256" cy="256" r="248" fill="#FFFFFF" />
  <!-- Dark Thekki Killer Whale Silhouette -->
  <g transform="translate({offset:.2f}, {offset:.2f}) scale({scale:.4f})">
    <path fill-rule="evenodd" clip-rule="evenodd" d="{d_str}" fill="#0F172A" />
  </g>
</svg>'''

with open('dashboard/public/favicon.svg', 'w', encoding='utf-8') as f:
    f.write(favicon_svg)

print('favicon.svg written with outer white circle!')

# Generate raster PNGs and ICO
size = 512
orig = Image.open(r'C:/Users/izzumhd/.gemini/antigravity/brain/0051daa1-ebc7-4228-8601-5d2d8d72e76a/.user_uploaded/media_1791825108558_eeb474bd.png').convert('RGBA')
orig_arr = np.array(orig)

gray = cv2.cvtColor(orig_arr, cv2.COLOR_RGBA2GRAY)
_, thresh = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY_INV)

h, w = thresh.shape
mask = np.zeros((h+2, w+2), np.uint8)
outside = thresh.copy()
cv2.floodFill(outside, mask, (0, 0), 128)
logo_alpha = np.where(outside == 128, 0, 255).astype(np.uint8)

coords = cv2.findNonZero(logo_alpha)
bx, by, bw, bh = cv2.boundingRect(coords)
cropped_logo = logo_alpha[by:by+bh, bx:bx+bw]

target_logo_dim = int(size * 0.74)
max_dim = max(bw, bh)
s = target_logo_dim / max_dim
new_w = int(bw * s)
new_h = int(bh * s)

resized_logo = cv2.resize(cropped_logo, (new_w, new_h), interpolation=cv2.INTER_LANCZOS4)

result = np.zeros((size, size, 4), dtype=np.uint8)
cv2.circle(result, (size//2, size//2), int(size*0.485), (255, 255, 255, 255), -1, cv2.LINE_AA)

pos_x = (size - new_w) // 2
pos_y = (size - new_h) // 2

logo_norm = (resized_logo.astype(float) / 255.0)[:, :, None]
dark_color = np.array([15, 23, 42, 255], dtype=float)

roi = result[pos_y:pos_y+new_h, pos_x:pos_x+new_w]
blended = roi * (1.0 - logo_norm) + dark_color * logo_norm
result[pos_y:pos_y+new_h, pos_x:pos_x+new_w] = blended.astype(np.uint8)

fav_img = Image.fromarray(result)
fav_img.save('dashboard/public/favicon.png')
fav_img.resize((32, 32), Image.Resampling.LANCZOS).save('dashboard/public/favicon-32x32.png')
fav_img.resize((192, 192), Image.Resampling.LANCZOS).save('dashboard/public/favicon-192x192.png')
fav_img.save('dashboard/public/favicon.ico', sizes=[(16,16), (32,32), (48,48), (64,64)])

print('All favicon formats (SVG, PNG 32x32, PNG 192x192, ICO) generated successfully!')
