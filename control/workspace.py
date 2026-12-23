import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Arc
from kinematics import fk
from limits_parameters import LIMITS, l1, l2

def draw_eslabon1(ax, l1, ancho2=8.0, radio1=5.0):
    diam1 = 2 * radio1
    x_left1 = -radio1
    x_right1 = radio1
    y_bottom1 = 0
    y_top1 = l1
    x_cruce = ancho2 / 2
    if x_left1 < -x_cruce:
        ax.plot([x_left1, x_left1], [y_bottom1, y_top1], color='black', lw=2, zorder=2, label='Eslabón 1')
    if x_right1 > x_cruce:
        ax.plot([x_right1, x_right1], [y_bottom1, y_top1], color='black', lw=2, zorder=2)
    arc_bottom1 = Arc((0, y_bottom1), diam1, diam1, angle=0, theta1=180, theta2=360, edgecolor='black', lw=2, zorder=2)
    ax.add_patch(arc_bottom1)
    if ancho2 < 2*radio1:
        ang_corte = np.degrees(np.arccos(ancho2/(2*radio1)))
        arc_top1_left = Arc((0, y_top1), diam1, diam1, angle=0, theta1=0, theta2=ang_corte, edgecolor='black', lw=2, zorder=2)
        arc_top1_right = Arc((0, y_top1), diam1, diam1, angle=0, theta1=180-ang_corte, theta2=180, edgecolor='black', lw=2, zorder=2)
        ax.add_patch(arc_top1_left)
        ax.add_patch(arc_top1_right)

def draw_base(ax, l1, radio_base=6.0, radio1=5.0):
    diam_base = 2 * radio_base
    y_base_bottom = -18.0
    y_base_top = 0.0
    x_base_left = -radio_base
    x_base_right = radio_base
    if x_base_left < -radio1:
        ax.plot([x_base_left, x_base_left], [y_base_bottom, y_base_top], color='black', lw=2, zorder=1, label='Base')
    if x_base_right > radio1:
        ax.plot([x_base_right, x_base_right], [y_base_bottom, y_base_top], color='black', lw=2, zorder=1)
    ax.plot([x_base_left, x_base_right], [y_base_bottom, y_base_bottom], color='black', lw=2, zorder=1)
    if radio1 < radio_base:
        ang_corte_base = np.degrees(np.arccos(radio1 / radio_base))
        arc_base_left = Arc((0, y_base_top), diam_base, diam_base, angle=0, theta1=0, theta2=ang_corte_base, edgecolor='black', lw=2, zorder=1)
        arc_base_right = Arc((0, y_base_top), diam_base, diam_base, angle=0, theta1=180-ang_corte_base, theta2=180, edgecolor='black', lw=2, zorder=1)
        ax.add_patch(arc_base_left)
        ax.add_patch(arc_base_right)
    else:
        arc_base = Arc((0, y_base_top), diam_base, diam_base, angle=0, theta1=0, theta2=180, edgecolor='black', lw=2, zorder=1)
        ax.add_patch(arc_base)

def draw_eslabon2(ax, l1, l2, ancho=8.0):
    x_left2 = -ancho/2
    x_right2 = ancho/2
    y_bottom2 = l1
    y_top2 = l1 + l2
    ax.plot([x_left2, x_left2], [y_bottom2, y_top2], color='black', lw=2, zorder=10, label='Eslabón 2')
    ax.plot([x_right2, x_right2], [y_bottom2, y_top2], color='black', lw=2, zorder=10)
    arc_bottom2 = Arc((0, y_bottom2), ancho, ancho, angle=0, theta1=180, theta2=360, edgecolor='black', lw=2, zorder=11)
    ax.add_patch(arc_bottom2)
    arc_top2 = Arc((0, y_top2), ancho, ancho, angle=0, theta1=0, theta2=180, edgecolor='black', lw=2, zorder=11)
    ax.add_patch(arc_top2)
    
def compute_workspace_points(q1_min, q1_max, q2_min, q2_max, step):
    x_points = []
    y_points = []
    q2_min_lim, q2_max_lim = LIMITS['q2']
    for q1 in np.arange(q1_min, q1_max + step, step):
        for q2 in np.arange(max(q2_min, q2_min_lim), min(q2_max, q2_max_lim) + step, step):
            x, y, _, _ = fk(q1, q2, 0.0, 0.0)
            x_points.append(x)
            y_points.append(y)
    return x_points, y_points

def compute_workspace_contour(x_points, y_points, max_jump=2.0):
    points_np = np.array(list(zip(x_points, y_points)))
    thetas = np.arctan2(points_np[:,1], points_np[:,0])
    bins = np.linspace(-np.pi, np.pi, 360)
    idxs = np.digitize(thetas, bins)
    ext_pts = []
    int_pts = []
    last_ext = None
    last_int = None
    for idx in range(1, len(bins)):
        mask = idxs == idx
        if np.any(mask):
            rads = np.linalg.norm(points_np[mask], axis=1)
            ext = points_np[mask][np.argmax(rads)]
            inte = points_np[mask][np.argmin(rads)]
            if last_ext is not None and np.linalg.norm(ext - last_ext) > max_jump:
                ext_pts.append(np.nan * np.ones_like(ext))
            ext_pts.append(ext)
            last_ext = ext
            if last_int is not None and np.linalg.norm(inte - last_int) > max_jump:
                int_pts.append(np.nan * np.ones_like(inte))
            int_pts.append(inte)
            last_int = inte
    contour = np.vstack([
        ext_pts,
        [np.nan * np.ones_like(int_pts[0])],
        int_pts[::-1]
    ])
    return contour

def is_inside_workspace(x, y):
    global x_points, y_points
    r = np.hypot(x, y)
    theta = np.arctan2(y, x)
    bins = np.linspace(-np.pi, np.pi, 360)
    idx = np.digitize([theta], bins)[0]
    th = bins[idx-1] if idx > 0 else bins[0]
    points_np = np.array(list(zip(x_points, y_points)))
    rs = np.linalg.norm(points_np, axis=1)
    thetas = np.arctan2(points_np[:,1], points_np[:,0])
    idxs = np.digitize(thetas, bins)
    mask = idxs == idx
    if not np.any(mask):
        return False
    max_r = np.max(rs[mask])
    min_r = np.min(rs[mask])
    return min_r <= r <= max_r

Q1_STEP = 2.0
Q2_STEP = 2.0

q1_min, q1_max = LIMITS['q1']
q2_min, q2_max = LIMITS['q2']
x_points, y_points = compute_workspace_points(q1_min, q1_max, q2_min, q2_max, Q1_STEP)
contour = compute_workspace_contour(x_points, y_points)

if __name__ == "__main__":
    plt.figure(figsize=(8, 8))
    ax = plt.gca()

    def rot90(x, y):
        x = np.asarray(x)
        y = np.asarray(y)
        return y, -x

    # Dibujo de eslabón 1
    diam1 = 2 * 5.0
    x_left1 = -5.0
    x_right1 = 5.0
    y_bottom1 = 0
    y_top1 = l1
    x_cruce = 8.0 / 2
    if x_left1 < -x_cruce:
        xdat, ydat = rot90([x_left1, x_left1], [y_bottom1, y_top1])
        ax.plot(xdat, ydat, color='black', lw=2, zorder=2, label='Eslabón 1')
    if x_right1 > x_cruce:
        xdat, ydat = rot90([x_right1, x_right1], [y_bottom1, y_top1])
        ax.plot(xdat, ydat, color='black', lw=2, zorder=2)
    from matplotlib.patches import Arc
    xarc, yarc = rot90(0, y_bottom1)
    arc_bottom1 = Arc((xarc, yarc), diam1, diam1, angle=-90, theta1=180, theta2=360, edgecolor='black', lw=2, zorder=2)
    ax.add_patch(arc_bottom1)
    if 8.0 < 2*5.0:
        ang_corte = np.degrees(np.arccos(8.0/(2*5.0)))
        xarc, yarc = rot90(0, y_top1)
        arc_top1_left = Arc((xarc, yarc), diam1, diam1, angle=-90, theta1=0, theta2=ang_corte, edgecolor='black', lw=2, zorder=2)
        arc_top1_right = Arc((xarc, yarc), diam1, diam1, angle=-90, theta1=180-ang_corte, theta2=180, edgecolor='black', lw=2, zorder=2)
        ax.add_patch(arc_top1_left)
        ax.add_patch(arc_top1_right)

    # Dibujo de base
    diam_base = 2 * 6.0
    y_base_bottom = -18.0
    y_base_top = 0.0
    x_base_left = -6.0
    x_base_right = 6.0
    if x_base_left < -5.0:
        xdat, ydat = rot90([x_base_left, x_base_left], [y_base_bottom, y_base_top])
        ax.plot(xdat, ydat, color='black', lw=2, zorder=1, label='Base')
    if x_base_right > 5.0:
        xdat, ydat = rot90([x_base_right, x_base_right], [y_base_bottom, y_base_top])
        ax.plot(xdat, ydat, color='black', lw=2, zorder=1)
    xdat, ydat = rot90([x_base_left, x_base_right], [y_base_bottom, y_base_bottom])
    ax.plot(xdat, ydat, color='black', lw=2, zorder=1)
    if 5.0 < 6.0:
        ang_corte_base = np.degrees(np.arccos(5.0 / 6.0))
        xarc, yarc = rot90(0, y_base_top)
        arc_base_left = Arc((xarc, yarc), diam_base, diam_base, angle=-90, theta1=0, theta2=ang_corte_base, edgecolor='black', lw=2, zorder=1)
        arc_base_right = Arc((xarc, yarc), diam_base, diam_base, angle=-90, theta1=180-ang_corte_base, theta2=180, edgecolor='black', lw=2, zorder=1)
        ax.add_patch(arc_base_left)
        ax.add_patch(arc_base_right)
    else:
        xarc, yarc = rot90(0, y_base_top)
        arc_base = Arc((xarc, yarc), diam_base, diam_base, angle=-90, theta1=0, theta2=180, edgecolor='black', lw=2, zorder=1)
        ax.add_patch(arc_base)

    # Dibujo de eslabón 2
    x_left2 = -8.0/2
    x_right2 = 8.0/2
    y_bottom2 = l1
    y_top2 = l1 + l2
    xdat, ydat = rot90([x_left2, x_left2], [y_bottom2, y_top2])
    ax.plot(xdat, ydat, color='black', lw=2, zorder=10, label='Eslabón 2')
    xdat, ydat = rot90([x_right2, x_right2], [y_bottom2, y_top2])
    ax.plot(xdat, ydat, color='black', lw=2, zorder=10)
    xarc, yarc = rot90(0, y_bottom2)
    arc_bottom2 = Arc((xarc, yarc), 8.0, 8.0, angle=-90, theta1=180, theta2=360, edgecolor='black', lw=2, zorder=11)
    ax.add_patch(arc_bottom2)
    xarc, yarc = rot90(0, y_top2)
    arc_top2 = Arc((xarc, yarc), 8.0, 8.0, angle=-90, theta1=0, theta2=180, edgecolor='black', lw=2, zorder=11)
    ax.add_patch(arc_top2)

    # Preguntar terminal
    try:
        paso = float(input('Ángulo de paso/resolución (grados, default 2.0): ') or 2.0)
    except ValueError:
        paso = 2.0
    guardar = input('¿Guardar imagen? (s/n, default n): ').strip().lower() in ('s', 'si', 'y', 'yes', '1')

    # Puntos y contorno
    x_points, y_points = compute_workspace_points(q1_min, q1_max, q2_min, q2_max, paso)
    contour = compute_workspace_contour(x_points, y_points)

    ax.scatter(x_points, y_points, s=2, color='blue', alpha=0.6, label='Puntos alcanzables')
    ax.plot(contour[:,0], contour[:,1], 'r-', lw=2, label='Contorno')

    # Cajita de reg
    rect_x = [-6, -8.7, -8.7, -6, -6]
    rect_y = [-3.3, -3.3, -9.6, -9.6, -3.3]
    rect_xr, rect_yr = rot90(rect_x, rect_y)
    ax.plot(rect_xr, rect_yr, color='black', lw=2, linestyle='-', label='Rectángulo área')
    eff_x, eff_y, eff_z, _ = fk(0, 0, 0, 0)
    eff_x2, eff_y2, eff_z2, _ = fk(0, 0, 4.4, 0)
    ax.plot(eff_x, eff_y, 'o', markersize=13, markeredgecolor='orangered', markerfacecolor='orange', label=f'Extremo(q3 = 0) : z = {eff_z:.2f}')
    ax.plot(eff_x2, eff_y2, 'o', markersize=13, markeredgecolor='deepskyblue', markerfacecolor='deepskyblue', label=f'Extremo(q3 = 4.4) : z = {eff_z2:.2f}')
    ax.set_title('Area de trabajo XY')
    ax.set_xlabel('X (cm)')
    ax.set_ylabel('Y (cm)')
    ax.set_aspect('equal')
    ax.grid(True, which='both', linestyle='--', alpha=0.5)
    min_x = int(np.floor(ax.get_xlim()[0] / 2) * 2)
    max_x = int(np.ceil(ax.get_xlim()[1] / 2) * 2)
    min_y = int(np.floor(ax.get_ylim()[0] / 2) * 2)
    max_y = int(np.ceil(ax.get_ylim()[1] / 2) * 2)
    ax.set_xticks(np.arange(min_x, max_x + 2, 2))
    ax.set_yticks(np.arange(min_y, max_y + 2, 2))
    max_range = max(max(np.abs(x_points)), max(np.abs(y_points)))
    arrow_len = max_range * 0.3
    ax.arrow(0, 0, arrow_len, 0, head_width=arrow_len*0.03, head_length=arrow_len*0.05, fc='crimson', ec='crimson', lw=2, length_includes_head=True, label='Eje X')
    ax.arrow(0, 0, 0, arrow_len, head_width=arrow_len*0.03, head_length=arrow_len*0.05, fc='seagreen', ec='seagreen', lw=2, length_includes_head=True, label='Eje Y')
    ax.text(arrow_len*1.05, 0, 'X', color='crimson', fontsize=13, fontweight='bold', va='center', ha='left')
    ax.text(0, arrow_len*1.05, 'Y', color='seagreen', fontsize=13, fontweight='bold', va='bottom', ha='center')
    handles, labels = ax.get_legend_handles_labels()
    legend_names = [
        'Puntos alcanzables',
        'Contorno',
        'Robot',
        f'Extremo(q3 = 0) : z = {eff_z:.2f}',
        f'Extremo(q3 = 4.4) : z = {eff_z2:.2f}'
    ]
    order = [i for name in legend_names for i, lab in enumerate(labels) if lab == name]
    if order:
        ax.legend([handles[i] for i in order], [labels[i] for i in order], fontsize=8, loc='upper right')
    else:
        ax.legend(fontsize=10, loc='upper right')
    if guardar:
        plt.savefig('workspacexy.png', dpi=150, bbox_inches='tight')
        print("✓ Imagen guardada como workspacexy.png")
    plt.show()