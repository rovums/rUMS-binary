import cv2
import numpy as np
import math

def fit_cubic_bezier(points, tolerance=1.2):
    """
    Fits cubic Bezier curves to a sequence of 2D points using Schneider's algorithm.
    """
    pts = np.array(points, dtype=np.float64)
    if len(pts) < 2:
        return []

    # Chord length parameterization
    def chord_length_parameterize(points):
        u = [0.0]
        for i in range(1, len(points)):
            u.append(u[i-1] + np.linalg.norm(points[i] - points[i-1]))
        total = u[-1]
        if total == 0:
            return np.linspace(0, 1, len(points))
        return np.array([x / total for x in u])

    def bezier_eval(p0, p1, p2, p3, t):
        s = 1.0 - t
        return (s**3)[:, None] * p0 + (3 * s**2 * t)[:, None] * p1 + (3 * s * t**2)[:, None] * p2 + (t**3)[:, None] * p3

    def generate_bezier(points, u, t_hat1, t_hat2):
        p0 = points[0]
        p3 = points[-1]

        # Compute A
        A = np.zeros((len(points), 2, 2))
        for i, t in enumerate(u):
            s = 1.0 - t
            b1 = 3 * s**2 * t
            b2 = 3 * s * t**2
            A[i, 0] = t_hat1 * b1
            A[i, 1] = t_hat2 * b2

        # C and X matrices
        C = np.zeros((2, 2))
        X = np.zeros(2)

        for i, t in enumerate(u):
            C[0, 0] += np.dot(A[i, 0], A[i, 0])
            C[0, 1] += np.dot(A[i, 0], A[i, 1])
            C[1, 0] = C[0, 1]
            C[1, 1] += np.dot(A[i, 1], A[i, 1])

            s = 1.0 - t
            b0 = s**3
            b3 = t**3
            p_approx = b0 * p0 + b3 * p3
            diff = points[i] - p_approx
            X[0] += np.dot(diff, A[i, 0])
            X[1] += np.dot(diff, A[i, 1])

        # Compute determinants
        det_C0_C1 = C[0, 0] * C[1, 1] - C[1, 0] * C[0, 1]
        det_C0_X  = C[0, 0] * X[1] - C[1, 0] * X[0]
        det_X_C1  = X[0] * C[1, 1] - X[1] * C[0, 1]

        if det_C0_C1 == 0:
            alpha_l = 0.0
            alpha_r = 0.0
        else:
            alpha_l = det_X_C1 / det_C0_C1
            alpha_r = det_C0_X / det_C0_C1

        seg_len = np.linalg.norm(p3 - p0)
        epsilon = 1e-6 * seg_len

        if alpha_l < epsilon or alpha_r < epsilon:
            alpha_l = alpha_r = seg_len / 3.0

        p1 = p0 + t_hat1 * alpha_l
        p2 = p3 + t_hat2 * alpha_r
        return p0, p1, p2, p3

    def compute_max_error(points, p0, p1, p2, p3, u):
        curve_pts = bezier_eval(p0, p1, p2, p3, u)
        dists = np.linalg.norm(points - curve_pts, axis=1)
        max_idx = np.argmax(dists)
        return dists[max_idx], max_idx

    def fit_cubic(points, t_hat1, t_hat2, tol):
        if len(points) == 2:
            dist = np.linalg.norm(points[1] - points[0]) / 3.0
            p0 = points[0]
            p3 = points[1]
            p1 = p0 + t_hat1 * dist
            p2 = p3 + t_hat2 * dist
            return [(p0, p1, p2, p3)]

        u = chord_length_parameterize(points)
        p0, p1, p2, p3 = generate_bezier(points, u, t_hat1, t_hat2)
        max_err, split_idx = compute_max_error(points, p0, p1, p2, p3, u)

        if max_err < tol:
            return [(p0, p1, p2, p3)]

        # Re-parameterize iteration
        for _ in range(4):
            # Newton Raphson parameter adjustment could go here, or we can split
            break

        # If error still too high, split at split_idx
        if split_idx <= 0 or split_idx >= len(points) - 1:
            split_idx = len(points) // 2

        # Center tangent
        v1 = points[split_idx] - points[split_idx - 1]
        v2 = points[split_idx + 1] - points[split_idx]
        t_center = (v1 + v2) / 2.0
        norm = np.linalg.norm(t_center)
        if norm > 0:
            t_center /= norm
        else:
            t_center = np.array([1.0, 0.0])

        curves = fit_cubic(points[:split_idx+1], t_hat1, t_center, tol)
        curves += fit_cubic(points[split_idx:], -t_center, t_hat2, tol)
        return curves

    # Find initial tangents
    v_start = pts[1] - pts[0]
    norm_start = np.linalg.norm(v_start)
    t_hat1 = v_start / norm_start if norm_start > 0 else np.array([1.0, 0.0])

    v_end = pts[-2] - pts[-1]
    norm_end = np.linalg.norm(v_end)
    t_hat2 = v_end / norm_end if norm_end > 0 else np.array([-1.0, 0.0])

    return fit_cubic(pts, t_hat1, t_hat2, tolerance)

def trace_image(image_path, tolerance=1.2):
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    _, thresh = cv2.threshold(img, 128, 255, cv2.THRESH_BINARY_INV)

    contours, hierarchy = cv2.findContours(thresh, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
    print(f"Total contours: {len(contours)}")

    # Hierarchy: [Next, Previous, First_Child, Parent]
    # Bounding box of all
    all_pts = np.vstack([contours[0], contours[1]])
    min_x, min_y, w, h = cv2.boundingRect(all_pts)
    
    # We want a nice square viewBox, e.g. 512x512 with 32px margin -> 448x448 content
    target_size = 512
    margin = 40
    content_size = target_size - 2 * margin
    scale = content_size / max(w, h)
    
    offset_x = margin + (content_size - w * scale) / 2.0 - min_x * scale
    offset_y = margin + (content_size - h * scale) / 2.0 - min_y * scale

    paths = []
    
    for i in range(len(contours)):
        cnt = contours[i].squeeze()
        # Ensure closed loop
        cnt_closed = np.vstack([cnt, cnt[0]])
        
        # Fit beziers
        beziers = fit_cubic_bezier(cnt_closed, tolerance=tolerance)
        print(f"Contour {i} ({len(cnt)} pts) -> {len(beziers)} Bezier segments")

        d_str = ""
        for j, (p0, p1, p2, p3) in enumerate(beziers):
            s0 = (p0[0] * scale + offset_x, p0[1] * scale + offset_y)
            s1 = (p1[0] * scale + offset_x, p1[1] * scale + offset_y)
            s2 = (p2[0] * scale + offset_x, p2[1] * scale + offset_y)
            s3 = (p3[0] * scale + offset_x, p3[1] * scale + offset_y)
            
            if j == 0:
                d_str += f"M {s0[0]:.2f} {s0[1]:.2f} "
            d_str += f"C {s1[0]:.2f} {s1[1]:.2f} {s2[0]:.2f} {s2[1]:.2f} {s3[0]:.2f} {s3[1]:.2f} "
        d_str += "Z "
        paths.append((i, hierarchy[0][i], d_str))

    return paths, target_size

if __name__ == '__main__':
    src = r'C:/Users/izzumhd/.gemini/antigravity/brain/0051daa1-ebc7-4228-8601-5d2d8d72e76a/.user_uploaded/media_1791825108558_eeb474bd.png'
    paths, size = trace_image(src, tolerance=1.2)
    
    # Combined path for main body (Contour 1: head, Contour 2: eye hole)
    # and Contour 0 (small chin fin)
    # Using fill-rule="evenodd" allows Contour 1 + Contour 2 + Contour 0 in one single path!
    combined_d = " ".join([p[2] for p in paths])
    
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {size} {size}" fill="none">
  <path fill-rule="evenodd" clip-rule="evenodd" d="{combined_d}" fill="currentColor" />
</svg>'''
    
    output_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'assets', 'thekki_logo.svg')
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, 'w') as f:
        f.write(svg)
    print(f"SVG generated successfully: {output_path}")
