#!/usr/bin/env python3
"""Extract the track centerline skeleton from the saved SLAM map.

The saved map is binary (only occupied=0 / free=254, no "unknown" gray),
so the huge unexplored area outside the track also reads as "free". We
isolate the real navigable corridor by keeping only free pixels within
`half_width_m` of a wall, then taking the largest connected component of
that band. The real corridor is bounded by walls on both sides (full
width = 2*half_width_m), while the spurious bands just inside the inner
wall or just outside the outer wall are bounded by the threshold on only
one side (width = half_width_m) and so come out smaller.
"""
import sys
import yaml
import numpy as np
from PIL import Image
from scipy import ndimage
from skimage.morphology import skeletonize, opening, disk
from skimage.measure import label, regionprops

MAP_DIR = "/home/attiahimself/f1tenth_ws/src/slam_config"
YAML_PATH = f"{MAP_DIR}/levine_slam_map.yaml"
HALF_WIDTH_M = 1.2  # must be >= half the narrowest corridor width


def load_map():
    with open(YAML_PATH) as f:
        meta = yaml.safe_load(f)
    img = Image.open(f"{MAP_DIR}/{meta['image'].split('/')[-1]}")
    arr = np.array(img)
    return arr, meta


def main():
    arr, meta = load_map()
    resolution = meta["resolution"]
    occ_mask = arr < 128
    free_mask = ~occ_mask

    dist_to_wall = ndimage.distance_transform_edt(free_mask) * resolution
    half_width_px_thresh = HALF_WIDTH_M

    candidate = free_mask & (dist_to_wall < half_width_px_thresh)
    labeled = label(candidate, connectivity=2)
    regions = regionprops(labeled)
    if not regions:
        print("No candidate regions found — adjust HALF_WIDTH_M.")
        sys.exit(1)

    regions.sort(key=lambda r: r.area, reverse=True)
    print("Top candidate connected components (label, area_px, area_m2, bbox):")
    for r in regions[:5]:
        print(f"  {r.label}: {r.area}px  {r.area * resolution**2:.1f}m^2  bbox={r.bbox}")

    corridor_label = regions[0].label
    corridor_mask = labeled == corridor_label

    # Smooth away small wall notches and fill small holes (e.g. a support
    # pillar standing in a corridor/junction) so they don't turn into tiny
    # sub-loops in the skeleton — those have no degree-1 endpoint, so
    # leaf-pruning alone can't remove them later.
    smooth_radius_px = int(round(0.3 / resolution))
    selem = disk(smooth_radius_px)
    corridor_mask = ndimage.binary_closing(ndimage.binary_opening(corridor_mask, structure=selem), structure=selem)

    skeleton = skeletonize(corridor_mask)
    n_skel_px = int(skeleton.sum())
    print(f"\nSelected component {corridor_label}, skeleton has {n_skel_px} pixels "
          f"(~{n_skel_px * resolution:.1f}m of centerline at 1px-per-pixel-step, rough).")

    np.save(f"{MAP_DIR}/corridor_mask.npy", corridor_mask)
    np.save(f"{MAP_DIR}/centerline_skeleton.npy", skeleton)

    # Visualization overlay for sanity check
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    overlay = np.stack([arr, arr, arr], axis=-1).astype(np.uint8)
    overlay[corridor_mask] = (overlay[corridor_mask] * 0.5 + np.array([0, 100, 0]) * 0.5).astype(np.uint8)
    overlay[skeleton] = [255, 0, 0]
    plt.figure(figsize=(10, 10))
    plt.imshow(overlay, origin="upper")
    plt.title(f"Corridor mask (green) + skeleton (red) — component {corridor_label}")
    plt.savefig(f"{MAP_DIR}/centerline_debug.png", dpi=150)
    print(f"Saved debug overlay to {MAP_DIR}/centerline_debug.png")


if __name__ == "__main__":
    main()
